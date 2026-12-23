#pragma once
// SDK isolation boundary: no KDL/Eigen/SDK types cross this interface.
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
namespace aviator {
struct RokaeSample {
    double received_time = 0; // Monotonic receipt time; repeated reads retain this timestamp.
    std::array<double, 7> position{}, velocity{};
    std::array<double, 16> tcp{};
};
struct RokaeTiming {
    unsigned long long callbacks = 0;
    double max_gap_ms = 0, max_callback_us = 0;
    int policy = -1, priority = -1;
    unsigned long long drained = 0;
};
class RokaeArm {
  public:
    RokaeArm(const std::string& ip, const std::string& local_ip, const std::array<double, 16>& tool,
             const std::array<double, 7>& stiffness);
    ~RokaeArm();
    std::array<double, 7> position() const;
    std::string diagnostics() const;
    RokaeTiming timing() const;
    void beginTargetTrace(const std::array<double, 7>& expected);
    void pollTargetTrace();
    bool motionFailed() const;
    void prepare(const std::function<void()>& cancelled = [] {}); // 上电前及 SDK 阶段间检查取消。
    void start(
        std::function<std::array<double, 7>(const RokaeSample&)> callback,
        std::function<void(const std::array<double, 7>&)> initialize_target,
        const std::function<void()>& cancelled = [] {});
    void pauseImpedance(const std::function<void()>& cancelled = [] {});
    void rebuildImpedance(const std::array<double, 7>&, bool calibrate,
                          const std::function<void()>& cancelled);
    void resumeImpedance(const std::function<void()>& check);
    void stop();
    void emergencyStop(); // Power off and read back powerState before receiver/trace cleanup.
  private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace aviator
