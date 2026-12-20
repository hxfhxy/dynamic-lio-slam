#pragma once

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include "my_nav2_interfaces/msg/mapping_keyframe.hpp"

namespace my_nav2_mapping
{
// The subscription never waits on PGO, projection or disk I/O. Apply
// backpressure only at the hard limit, never evict a numbered keyframe.
class KeyframeQueue
{
public:
  using Message = my_nav2_interfaces::msg::MappingKeyframe::SharedPtr;
  using Handler = std::function<void(const Message &)>;

  explicit KeyframeQueue(Handler handle)
  : worker_([this, handle = std::move(handle)] {
        for (;;) {
          Message next;
          {
            std::unique_lock lock(mutex_);
            changed_.wait(lock, [this] {return closed_ || !pending_.empty();});
            if (pending_.empty()) {return;}
            next = std::move(pending_.front());
            pending_.pop_front();
          }
          changed_.notify_all();
          handle(next);
          {
            std::lock_guard lock(mutex_);
            ++completed_;
          }
          changed_.notify_all();
        }
      }) {}

  ~KeyframeQueue() {close();}

  void push(Message msg)
  {
    std::unique_lock lock(mutex_);
    changed_.wait(lock, [this] {return closed_ || pending_.size() < 128;});
    if (closed_) {return;}
    pending_.push_back(std::move(msg));
    ++received_;
    peak_ = std::max(peak_, received_ - completed_);
    changed_.notify_all();
  }

  // A save request waits only for observations accepted before that request.
  void flush()
  {
    std::unique_lock lock(mutex_);
    const auto target = received_;
    changed_.wait(lock, [&] {return completed_ >= target;});
  }

  void close()
  {
    {
      std::lock_guard lock(mutex_);
      closed_ = true;
    }
    changed_.notify_all();
    if (worker_.joinable()) {worker_.join();}
  }

  size_t backlog()
  {
    std::lock_guard lock(mutex_);
    return received_ - completed_;
  }
  // Called only after close() has joined the worker.
  size_t peak() const {return peak_;}
  size_t received() const {return received_;}

private:
  std::mutex mutex_;
  std::condition_variable changed_;
  std::deque<Message> pending_;
  bool closed_{false};
  size_t received_{0}, completed_{0}, peak_{0};
  std::thread worker_;
};
}  // namespace my_nav2_mapping
