#ifndef RL_MASTER_RUNTIME_ASYNC_POLICY_EXECUTOR_H
#define RL_MASTER_RUNTIME_ASYNC_POLICY_EXECUTOR_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace rl_master::runtime
{

struct AsyncStateSnapshot
{
    uint64_t seq = 0;
    double stamp_s = 0.0;
    std::vector<float> observation;
};

struct AsyncActionPacket
{
    uint64_t seq = 0;
    uint64_t source_state_seq = 0;
    double state_stamp_s = 0.0;
    double ready_stamp_s = 0.0;
    double inference_ms = 0.0;
    std::vector<float> action;
    bool valid = false;
    bool fault = false;
    std::string error_message;
};

// Decouples the high-frequency (500-1000Hz) real-time control loop from heavy
// low-frequency (20-100Hz) policy/perception inference via latest-value handoff.
// The RT loop never blocks waiting on neural network inference.
class AsyncPolicyExecutor
{
public:
    using InferenceFn = std::function<std::vector<float>(const AsyncStateSnapshot &)>;

    explicit AsyncPolicyExecutor(InferenceFn inference_fn);
    ~AsyncPolicyExecutor();

    AsyncPolicyExecutor(const AsyncPolicyExecutor &) = delete;
    AsyncPolicyExecutor &operator=(const AsyncPolicyExecutor &) = delete;

    void start();
    void stop();
    bool isRunning() const { return running_.load(std::memory_order_acquire); }

    // Non-blocking latest-state submission from the RT control loop.
    // Overwrites any unconsumed pending snapshot so inference always sees the freshest state.
    void submitState(AsyncStateSnapshot snapshot);

    // O(1) non-blocking read of the most recently completed action packet.
    bool latestAction(AsyncActionPacket *out_packet) const;

    // Deterministic synchronous execution path (for lockstep sim2sim replay).
    bool stepSync(const AsyncStateSnapshot &snapshot, AsyncActionPacket *out_packet);

    uint64_t completedInferences() const { return completed_inferences_.load(std::memory_order_acquire); }
    uint64_t overwrittenSnapshots() const { return overwritten_snapshots_.load(std::memory_order_acquire); }

private:
    void workerLoop();
    AsyncActionPacket executeOnce(const AsyncStateSnapshot &snapshot);

    InferenceFn inference_fn_;
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> completed_inferences_{0};
    std::atomic<uint64_t> overwritten_snapshots_{0};

    mutable std::mutex input_mutex_;
    std::condition_variable input_cv_;
    bool has_pending_input_ = false;
    AsyncStateSnapshot pending_input_;

    mutable std::mutex output_mutex_;
    AsyncActionPacket latest_output_;

    std::thread worker_;
};

} // namespace rl_master::runtime

#endif // RL_MASTER_RUNTIME_ASYNC_POLICY_EXECUTOR_H
