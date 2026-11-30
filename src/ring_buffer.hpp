#pragma once

#include <array>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>
#include <utility>

namespace telemetry {

template <typename T, std::size_t Capacity>
class BoundedRingBuffer {
  static_assert(Capacity >= 2, "BoundedRingBuffer Capacity must be at least 2");

 public:
  BoundedRingBuffer() = default;
  BoundedRingBuffer(const BoundedRingBuffer&) = delete;
  BoundedRingBuffer& operator=(const BoundedRingBuffer&) = delete;

  // Non-blocking push for real-time ingestion. Returns false if full or closed.
  bool TryPush(const T& item) {
    {
      std::unique_lock lock(mutex_);
      if (closed_ || count_ == Capacity) {
        return false;
      }
      storage_[tail_] = item;
      tail_ = (tail_ + 1) % Capacity;
      ++count_;
    }
    not_empty_cv_.notify_one();
    return true;
  }

  // Blocking push for lossless offline SIL replay. Returns false if closed while waiting.
  bool PushBlocking(const T& item) {
    {
      std::unique_lock lock(mutex_);
      not_full_cv_.wait(lock, [this] { return count_ < Capacity || closed_; });
      if (closed_) {
        return false;
      }
      storage_[tail_] = item;
      tail_ = (tail_ + 1) % Capacity;
      ++count_;
    }
    not_empty_cv_.notify_one();
    return true;
  }

  // Blocking pop for consumer thread. Drains remaining items after Close() before returning nullopt.
  std::optional<T> PopBlocking() {
    T item{};
    {
      std::unique_lock lock(mutex_);
      not_empty_cv_.wait(lock, [this] { return count_ > 0 || closed_; });
      if (count_ == 0 && closed_) {
        return std::nullopt;
      }
      item = std::move(storage_[head_]);
      head_ = (head_ + 1) % Capacity;
      --count_;
    }
    not_full_cv_.notify_one();
    return item;
  }

  void Close() {
    {
      std::unique_lock lock(mutex_);
      closed_ = true;
    }
    not_empty_cv_.notify_all();
    not_full_cv_.notify_all();
  }

  [[nodiscard]] std::size_t Size() const {
    std::unique_lock lock(mutex_);
    return count_;
  }

  [[nodiscard]] bool Empty() const {
    std::unique_lock lock(mutex_);
    return count_ == 0;
  }

  [[nodiscard]] bool Closed() const {
    std::unique_lock lock(mutex_);
    return closed_;
  }

 private:
  std::array<T, Capacity> storage_{};
  std::size_t head_{0};
  std::size_t tail_{0};
  std::size_t count_{0};
  bool closed_{false};
  mutable std::mutex mutex_;
  std::condition_variable not_empty_cv_;
  std::condition_variable not_full_cv_;
};

}  // namespace telemetry
