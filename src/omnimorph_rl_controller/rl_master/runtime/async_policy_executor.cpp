#include "rl_master/runtime/async_policy_executor.h"

#include <chrono>
#include <stdexcept>

#include "rl_master/rl_protocol.h"

namespace rl_master::runtime
{

AsyncPolicyExecutor::AsyncPolicyExecutor(InferenceFn inference_fn)
    : inference_fn_(std::move(inference_fn))
{
    if (!inference_fn_)
    {
        throw std::invalid_argument("AsyncPolicyExecutor requires a valid InferenceFn");
    }
}

AsyncPolicyExecutor::~AsyncPolicyExecutor()
{
    stop();
}

void AsyncPolicyExecutor::start()
{
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
    {
        return;
    }
    worker_ = std::thread([this]() { workerLoop(); });
}

void AsyncPolicyExecutor::stop()
{
    bool expected = true;
    if (!running_.compare_exchange_strong(expected, false, std::memory_order_acq_rel))
    {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        input_cv_.notify_all();
    }
    if (worker_.joinable())
    {
        worker_.join();
    }
}

void AsyncPolicyExecutor::submitState(AsyncStateSnapshot snapshot)
{
    {
        std::lock_guard<std::mutex> lock(input_mutex_);
        if (has_pending_input_)
        {
            overwritten_snapshots_.fetch_add(1, std::memory_order_relaxed);
        }
        pending_input_ = std::move(snapshot);
        has_pending_input_ = true;
    }
    input_cv_.notify_one();
}

bool AsyncPolicyExecutor::latestAction(AsyncActionPacket *out_packet) const
{
    if (!out_packet)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (!latest_output_.valid && !latest_output_.fault)
    {
        return false;
    }
    *out_packet = latest_output_;
    return true;
}

bool AsyncPolicyExecutor::stepSync(const AsyncStateSnapshot &snapshot, AsyncActionPacket *out_packet)
{
    AsyncActionPacket packet = executeOnce(snapshot);
    {
        std::lock_guard<std::mutex> lock(output_mutex_);
        latest_output_ = packet;
    }
    if (out_packet)
    {
        *out_packet = std::move(packet);
    }
    return !latest_output_.fault;
}

AsyncActionPacket AsyncPolicyExecutor::executeOnce(const AsyncStateSnapshot &snapshot)
{
    AsyncActionPacket packet;
    packet.source_state_seq = snapshot.seq;
    packet.state_stamp_s = snapshot.stamp_s;

    const auto t0 = std::chrono::steady_clock::now();
    try
    {
        packet.action = inference_fn_(snapshot);
        packet.valid = true;
        packet.fault = false;
    }
    catch (const std::exception &e)
    {
        packet.valid = false;
        packet.fault = true;
        packet.error_message = e.what();
    }
    catch (...)
    {
        packet.valid = false;
        packet.fault = true;
        packet.error_message = "unknown exception during policy inference";
    }
    const auto t1 = std::chrono::steady_clock::now();
    packet.inference_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    packet.ready_stamp_s = rl_master::monotonicTimeSec();
    packet.seq = completed_inferences_.fetch_add(1, std::memory_order_acq_rel) + 1;
    return packet;
}

void AsyncPolicyExecutor::workerLoop()
{
    while (running_.load(std::memory_order_acquire))
    {
        AsyncStateSnapshot snapshot;
        {
            std::unique_lock<std::mutex> lock(input_mutex_);
            input_cv_.wait(lock, [this]() {
                return !running_.load(std::memory_order_acquire) || has_pending_input_;
            });
            if (!running_.load(std::memory_order_acquire))
            {
                break;
            }
            snapshot = std::move(pending_input_);
            has_pending_input_ = false;
        }

        AsyncActionPacket packet = executeOnce(snapshot);
        {
            std::lock_guard<std::mutex> lock(output_mutex_);
            latest_output_ = std::move(packet);
        }
    }
}

} // namespace rl_master::runtime
