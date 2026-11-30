# 02 — Concurrency Model & Bounded Ring Buffer

## 1. Design Goals

- Decouple high-frequency packet ingestion (producer) from unpacking, 3D transformation, and sink emission (consumer).
- Zero dynamic allocations after construction (`std::array<T, Capacity>`).
- Zero data races, deadlocks, or leaks under AddressSanitizer (`--config=asan`).
- Deterministic, clean shutdown using C++20 `std::jthread` and `std::stop_token`.

## 2. `BoundedRingBuffer<T, Capacity>` Contract

Template parameters:
- `typename T` (e.g., `RawFrame`)
- `std::size_t Capacity` (must satisfy `Capacity >= 2`, enforced via `static_assert`).

Internal storage:
- `std::array<T, Capacity> storage_{};`
- `std::size_t head_{0};` (read index)
- `std::size_t tail_{0};` (write index)
- `std::size_t count_{0};` (current occupancy, `0 <= count_ <= Capacity`)
- `bool closed_{false};`
- `mutable std::mutex mutex_;`
- `std::condition_variable not_empty_cv_;`
- `std::condition_variable not_full_cv_;`

### Operations

1. **`bool TryPush(const T& item)`** (Non-blocking producer path):
   - Acquires `std::unique_lock lock(mutex_)`.
   - If `closed_` or `count_ == Capacity`, returns `false` immediately (caller increments `dropped_full` counter).
   - Writes `storage_[tail_] = item`, advances `tail_ = (tail_ + 1) % Capacity`, increments `count_`.
   - Releases lock and calls `not_empty_cv_.notify_one()`.
   - Returns `true`.

2. **`bool PushBlocking(const T& item)`** (Backpressure-aware SIL replay path):
   - Acquires `std::unique_lock lock(mutex_)`.
   - Waits on `not_full_cv_` until `count_ < Capacity || closed_`.
   - If `closed_`, returns `false`.
   - Writes item, advances `tail_`, increments `count_`, notifies `not_empty_cv_`, returns `true`.

3. **`std::optional<T> PopBlocking()`** (Consumer path):
   - Acquires `std::unique_lock lock(mutex_)`.
   - Waits on `not_empty_cv_` until `count_ > 0 || closed_`.
   - If `count_ == 0 && closed_`, returns `std::nullopt` (signals clean drain completion).
   - Reads `T item = storage_[head_]`, advances `head_ = (head_ + 1) % Capacity`, decrements `count_`.
   - Notifies `not_full_cv_.notify_one()` and returns `item`.

4. **`void Close()`**:
   - Acquires `std::unique_lock lock(mutex_)`.
   - Sets `closed_ = true`.
   - Calls `not_empty_cv_.notify_all()` and `not_full_cv_.notify_all()`.

5. **Inspectors**: `std::size_t Size() const`, `bool Empty() const`, `bool Closed() const`.

## 3. Backpressure Policy

- **SIL Replay Mode (`FrameRouter::IngestBlocking`)**: Uses `PushBlocking` so offline `.bin` replays never drop valid frames due to scheduler jitter.
- **Real-Time Non-Blocking Mode (`FrameRouter::Ingest`)**: Uses `TryPush`; if the buffer is full, returns `false` and increments `RouterStats::dropped_buffer_full` (drop-newest policy, deterministic and observable).

## 4. `FrameRouter` Lifecycle & Shutdown

`FrameRouter` owns:
- `BoundedRingBuffer<RawFrame, 256> queue_;`
- `std::jthread worker_;`
- `IFrameSink& sink_;`
- `CalibrationRegistry calibration_;`
- `RouterStats stats_;` (atomic counters: `frames_parsed`, `frames_rejected_parse`, `frames_dropped_full`, `frames_unknown_sensor`, `frames_emitted`).

### Deterministic Drain-on-Shutdown Sequence
1. Caller invokes `router.StopAndDrain()` (also called automatically in `~FrameRouter()`).
2. `queue_.Close()` is called first, waking the consumer thread if waiting on an empty queue.
3. The `std::jthread` worker continues calling `queue_.PopBlocking()` until `std::nullopt` is returned — guaranteeing **every validated frame already in the buffer is processed and emitted to `IFrameSink`** before exit.
4. `worker_.join()` completes cleanly (or `std::jthread` destructor joins automatically).
5. `StopAndDrain()` is idempotent (safe to call multiple times).
