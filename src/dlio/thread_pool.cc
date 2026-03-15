#include "dlio/thread_pool.h"

namespace dlio {

ThreadPool::ThreadPool(size_t numThreads, size_t maxQueueSize)
  : max_queue_size_(maxQueueSize), running_(true) {
  if (numThreads == 0) numThreads = 1;
  workers_.reserve(numThreads);
  for (size_t i = 0; i < numThreads; ++i) {
    workers_.emplace_back(&ThreadPool::workerLoop, this);
  }
}

ThreadPool::~ThreadPool() {
  stop();
}

void ThreadPool::stop() {
  bool expected = true;
  if (!running_.compare_exchange_strong(expected, false)) return;
  cv_.notify_all();
  cv_not_full_.notify_all();
  for (auto &t : workers_) {
    if (t.joinable()) t.join();
  }
  workers_.clear();
}

ThreadPool::Stats ThreadPool::getStats() const {
  Stats s;
  s.enqueued      = stat_enqueued_.load(std::memory_order_relaxed);
  s.rejected      = stat_rejected_.load(std::memory_order_relaxed);
  s.dropped       = stat_dropped_.load(std::memory_order_relaxed);
  s.block_timeout = stat_block_timeout_.load(std::memory_order_relaxed);
  s.peak_depth    = stat_peak_depth_.load(std::memory_order_relaxed);
  return s;
}

void ThreadPool::resetStats() {
  stat_enqueued_.store(0, std::memory_order_relaxed);
  stat_rejected_.store(0, std::memory_order_relaxed);
  stat_dropped_.store(0, std::memory_order_relaxed);
  stat_block_timeout_.store(0, std::memory_order_relaxed);
  stat_peak_depth_.store(0, std::memory_order_relaxed);
}

bool ThreadPool::enqueue(std::function<void()> task,
                         OverflowPolicy policy,
                         std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lk(mutex_);
  if (!running_) return false;

  while (max_queue_size_ > 0 && queue_.size() >= max_queue_size_) {
    if (policy == OverflowPolicy::DropOldest) {
      queue_.pop_front();
      stat_dropped_.fetch_add(1, std::memory_order_relaxed);
      break;
    }

    if (policy == OverflowPolicy::Reject) {
      stat_rejected_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }

    // Block policy
    if (timeout.count() <= 0) {
      cv_not_full_.wait(lk, [this] {
        return !running_ || max_queue_size_ == 0 || queue_.size() < max_queue_size_;
      });
    } else if (!cv_not_full_.wait_for(lk, timeout, [this] {
      return !running_ || max_queue_size_ == 0 || queue_.size() < max_queue_size_;
    })) {
      stat_block_timeout_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }

    if (!running_) return false;
  }

  queue_.emplace_back(std::move(task));

  // update peak depth
  uint64_t depth = queue_.size();
  uint64_t prev = stat_peak_depth_.load(std::memory_order_relaxed);
  while (depth > prev &&
         !stat_peak_depth_.compare_exchange_weak(prev, depth,
           std::memory_order_relaxed, std::memory_order_relaxed)) {}

  stat_enqueued_.fetch_add(1, std::memory_order_relaxed);
  lk.unlock();
  cv_.notify_one();
  return true;
}

void ThreadPool::workerLoop() {
  while (running_) {
    std::function<void()> task;
    {
      std::unique_lock<std::mutex> lk(mutex_);
      cv_.wait(lk, [this]{ return !this->running_ || !this->queue_.empty(); });
      if (!running_ && this->queue_.empty()) return;
      if (!this->queue_.empty()) {
        task = std::move(this->queue_.front());
        this->queue_.pop_front();
        cv_not_full_.notify_one();
      }
    }
    if (task) {
      try { task(); } catch (...) { /* swallow exceptions to keep worker alive */ }
    }
  }
  // drain remaining tasks
  while (true) {
    std::function<void()> t;
    {
      std::unique_lock<std::mutex> lk(mutex_);
      if (queue_.empty()) break;
      t = std::move(queue_.front()); queue_.pop_front();
      cv_not_full_.notify_one();
    }
    if (t) {
      try { t(); } catch (...) {}
    }
  }
}

} // namespace dlio
