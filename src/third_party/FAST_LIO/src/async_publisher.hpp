// AsyncPublisher: publish from a worker thread so the LIO loop never blocks.
//
// fastlio_mapping runs everything - the IMU/lidar callbacks and the whole
// estimator - in one single-threaded executor. With a RELIABLE subscriber that
// cannot keep up (RViz on a laptop over Wi-Fi, subscribed to the full-rate
// /cloud_registered), the DDS writer blocks inside publish(). While it is
// blocked no IMU callback runs, the 200 Hz IMU queue overflows, samples are
// lost and the filter integrates garbage: measured 10 Hz / 87 ms lag / 3 mm
// drift isolated vs 1.8 Hz / 5 s lag / 18 m drift with a remote RViz attached.
//
// Each topic gets its own thread and a small drop-oldest queue, so a slow
// subscriber delays only that topic's messages, never the estimator. QoS is
// unchanged (RELIABLE), so every existing subscriber still matches.
#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>

template <typename MsgT>
class AsyncPublisher
{
public:
    using SharedPtr = std::shared_ptr<AsyncPublisher<MsgT>>;

    AsyncPublisher(typename rclcpp::Publisher<MsgT>::SharedPtr pub, size_t max_queue)
    : pub_(std::move(pub)), max_queue_(max_queue), worker_([this] { run(); }) {}

    ~AsyncPublisher()
    {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            stop_ = true;
        }
        cv_.notify_one();
        if (worker_.joinable()) worker_.join();
    }

    AsyncPublisher(const AsyncPublisher &) = delete;
    AsyncPublisher & operator=(const AsyncPublisher &) = delete;

    // Never blocks on the network: copies the message into the queue,
    // dropping the oldest one if the worker is behind.
    void publish(const MsgT & msg)
    {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (queue_.size() >= max_queue_) {
                queue_.pop_front();
                ++dropped_;
            }
            queue_.push_back(msg);
        }
        cv_.notify_one();
    }

    size_t dropped() const { return dropped_; }

private:
    void run()
    {
        std::unique_lock<std::mutex> lock(mtx_);
        while (true) {
            cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
            if (stop_) return;
            MsgT msg = std::move(queue_.front());
            queue_.pop_front();
            lock.unlock();
            if (rclcpp::ok()) pub_->publish(msg);     // may block; only this thread waits
            lock.lock();
        }
    }

    typename rclcpp::Publisher<MsgT>::SharedPtr pub_;
    const size_t max_queue_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::deque<MsgT> queue_;
    bool stop_ = false;
    std::atomic<size_t> dropped_{0};
    std::thread worker_;      // last: every member above exists before it starts
};
