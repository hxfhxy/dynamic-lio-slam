#include "../src/keyframe_queue.hpp"

#include <future>
#include <vector>
#include <gtest/gtest.h>

namespace my_nav2_mapping
{
TEST(KeyframeQueue, ShutdownDrainsWaitingFramesInOrderAndRejectsLateInput)
{
  std::vector<uint64_t> archived;
  std::promise<void> unblock;
  auto gate = unblock.get_future().share();
  KeyframeQueue queue([&](const auto & msg) {
    gate.wait();
    archived.push_back(msg->id);
  });
  for (uint64_t i = 0; i < 100; ++i) {
    auto msg = std::make_shared<my_nav2_interfaces::msg::MappingKeyframe>();
    msg->id = i;
    queue.push(msg);
  }
  EXPECT_EQ(queue.backlog(), 100u);
  auto closing = std::async(std::launch::async, [&] {queue.close();});
  EXPECT_EQ(closing.wait_for(std::chrono::milliseconds(20)), std::future_status::timeout);
  unblock.set_value();
  closing.get();
  queue.push(std::make_shared<my_nav2_interfaces::msg::MappingKeyframe>());
  EXPECT_EQ(queue.received(), 100u);
  EXPECT_EQ(queue.peak(), 100u);
  EXPECT_EQ(queue.backlog(), 0u);
  ASSERT_EQ(archived.size(), 100u);
  for (size_t i = 0; i < archived.size(); ++i) {EXPECT_EQ(archived[i], i);}
}

TEST(KeyframeQueue, BurstBeyondCapacityAndSaveBarrierKeepAllFrames)
{
  size_t count = 0;
  KeyframeQueue queue([&](const auto &) {++count;});
  for (int i = 0; i < 500; ++i) {
    queue.push(std::make_shared<my_nav2_interfaces::msg::MappingKeyframe>());
  }
  queue.flush();
  EXPECT_EQ(count, 500u);
  queue.close();
  EXPECT_EQ(queue.received(), 500u);
  EXPECT_EQ(queue.backlog(), 0u);
}
}  // namespace my_nav2_mapping
