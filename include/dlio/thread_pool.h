// Simple reusable thread pool for DLIO
#pragma once

#include <vector>
#include <thread>
#include <deque>
#include <functional>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <memory>
#include <chrono>

namespace dlio {

class ThreadPool {
public:
  enum class OverflowPolicy {
    Reject,
    DropOldest,
    Block,
  };

  // numThreads: number of worker threads
  // maxQueueSize: 0 means unbounded
  ThreadPool(size_t numThreads, size_t maxQueueSize = 0);
  ~ThreadPool();

  // Enqueue a task using the requested overflow policy.
  bool enqueue(std::function<void()> task,
               OverflowPolicy policy = OverflowPolicy::Reject,
               std::chrono::milliseconds timeout = std::chrono::milliseconds(0));

  // Stop the pool and join workers
  void stop();

  // --- Statistics (thread-safe, reset by resetStats()) ---
  struct Stats {
    uint64_t enqueued      = 0;  // tasks successfully enqueued
    uint64_t rejected      = 0;  // tasks dropped by Reject policy
    uint64_t dropped       = 0;  // tasks dropped by DropOldest policy
    uint64_t block_timeout = 0;  // Block calls that timed out
    uint64_t peak_depth    = 0;  // maximum observed queue depth
  };
  Stats getStats() const;
  void  resetStats();

private:
  void workerLoop();

  std::vector<std::thread> workers_;
  std::deque<std::function<void()>> queue_;
  size_t max_queue_size_ = 0;

  std::mutex mutex_;
  std::condition_variable cv_; // for worker wake
  std::condition_variable cv_not_full_; // for producers waiting on capacity
  std::atomic<bool> running_{true};

  // atomic counters — updated inside enqueue() under mutex or atomically
  std::atomic<uint64_t> stat_enqueued_     {0};
  std::atomic<uint64_t> stat_rejected_     {0};
  std::atomic<uint64_t> stat_dropped_      {0};
  std::atomic<uint64_t> stat_block_timeout_{0};
  std::atomic<uint64_t> stat_peak_depth_   {0};
};

} // namespace dlio
