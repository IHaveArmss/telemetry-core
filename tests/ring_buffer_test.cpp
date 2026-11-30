#include "frame_router/ring_buffer.hpp"

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace telemetry {
namespace {

using frame_router::BoundedRingBuffer;

class RingBufferTest : public ::testing::Test {};

TEST_F(RingBufferTest, FifoOrderingAndWrapAround) {
  BoundedRingBuffer<int, 4> rb;
  for (int cycle = 0; cycle < 5; ++cycle) {
    const int base = cycle * 10;
    EXPECT_TRUE(rb.TryPush(base + 1));
    EXPECT_TRUE(rb.TryPush(base + 2));
    EXPECT_TRUE(rb.TryPush(base + 3));
    EXPECT_TRUE(rb.TryPush(base + 4));
    EXPECT_FALSE(rb.TryPush(999));  // Full

    for (int i = 1; i <= 4; ++i) {
      const auto val = rb.PopBlocking();
      ASSERT_TRUE(val.has_value());
      EXPECT_EQ(*val, base + i);
    }
    EXPECT_TRUE(rb.Empty());
  }
}

TEST_F(RingBufferTest, CloseDrainsRemainingItemsThenReturnsNullopt) {
  BoundedRingBuffer<int, 4> rb;
  ASSERT_TRUE(rb.TryPush(10));
  ASSERT_TRUE(rb.TryPush(20));
  rb.Close();

  EXPECT_FALSE(rb.TryPush(30));
  EXPECT_FALSE(rb.PushBlocking(30));

  EXPECT_EQ(rb.PopBlocking(), 10);
  EXPECT_EQ(rb.PopBlocking(), 20);
  EXPECT_EQ(rb.PopBlocking(), std::nullopt);
}

TEST_F(RingBufferTest, ConcurrentStressPreservesOrderWithZeroDrops) {
  constexpr int kNumItems = 10000;
  BoundedRingBuffer<int, 64> rb;
  std::vector<int> received;
  received.reserve(kNumItems);

  std::jthread consumer([&]() {
    while (auto item = rb.PopBlocking()) {
      received.push_back(*item);
    }
  });

  std::jthread producer([&]() {
    for (int i = 0; i < kNumItems; ++i) {
      EXPECT_TRUE(rb.PushBlocking(i));
    }
    rb.Close();
  });

  producer.join();
  consumer.join();

  ASSERT_EQ(received.size(), static_cast<std::size_t>(kNumItems));
  for (int i = 0; i < kNumItems; ++i) {
    EXPECT_EQ(received[static_cast<std::size_t>(i)], i);
  }
}

TEST_F(RingBufferTest, CloseUnblocksWaitingProducer) {
  BoundedRingBuffer<int, 2> rb;
  ASSERT_TRUE(rb.TryPush(1));
  ASSERT_TRUE(rb.TryPush(2));

  std::atomic<bool> push_result{true};
  std::jthread blocked_producer([&]() {
    push_result.store(rb.PushBlocking(3), std::memory_order_relaxed);
  });

  rb.Close();
  blocked_producer.join();
  EXPECT_FALSE(push_result.load(std::memory_order_relaxed));
}

}  // namespace
}  // namespace telemetry
