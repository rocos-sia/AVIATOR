#pragma once
#include "HandLink.hpp"
#include "motion.hpp"
#include <condition_variable>
#include <deque>
#include <future>
#include <thread>
namespace aviator {
// Owns non-RT bus IO. Planning consumes feedback snapshots; it never accesses an SDK.
class RemoteLink final : public DataLink {
  public:
    explicit RemoteLink(const MotionConfig&, bool authorize = true);
    ~RemoteLink() override;
    void heartbeat();
    void report(const std::string& state, const std::string& source = "NONE");
    void
    reportSystem(const Json&); // Immutable owner-thread FSM export, separate from executor phase.
    DeviceState snapshot(bool& fresh, bool* status_fresh = nullptr) const;
    void allowMotion(bool);  // Revoke queued output and asynchronously request device-local stop.
    void emergencyDisable(); // Sticky, asynchronous; bypasses the normal service mutex.
    Json emergencyStatus() const;
    void confirmOpenHands(const std::atomic<bool>& cancel) { hand_.confirmOpen(cancel); }
    void checkOpenHands() const { hand_.checkOpen(); }
    const std::string& session() const { return session_; }
    double getJointPosition(Side, int) const override;
    double getJointVelocity(Side, int) const override;
    std::array<double, 14> jointTargets() const override;
    double jointVelLimit(Side, int) const override;
    bool isEnabled(Side) const override;
    void enable(Side) override;
    void disable(Side) override;
    void setImpedanceProfile(bool following) override;
    GraspState graspState() const override;
    std::array<double, 2> readCameraWheel(const std::string&, uint64_t, uint64_t,
                                          const std::function<void()>&) override;
    uint64_t sendGraspCommand(GraspCommand) override;
    uint64_t sendGraspCommand(GraspCommand, const std::atomic<bool>*) override;
    void setJointPositions(const Joints&) override;
    void runTrajectory(const std::vector<JointFrame>&, const std::atomic<bool>&) override;
    void stopTrajectory() override;
    bool latestServoSupported() const override { return latest_supported_; }
    bool latestServo(const ServoGoal&) override;
    void finishLatestServo() override;
    void beginStream(const std::vector<JointFrame>&) override;
    void appendStream(const std::vector<JointFrame>&) override;
    size_t streamAhead() const override;
    void finishStream() override;
    void waitTick() override;
    double time() const override { return double(monotonic_us()) / 1e6; }
    std::string diagnostics() const override;

  private:
    friend struct RemoteLinkTestAccess; // Fault injection: block arm IO without blocking hand IO.
    Json operation(const std::string&, Json parameters = Json::object());
    void io();
    void emergencyIo();
    void trimStreamHistory(); // Caller holds mutex_; retain four samples behind feedback cursor.
    void handTarget(bool close, const std::atomic<bool>* cancel = nullptr);
    std::string servoFeedbackFailure(const char* context,
                                     uint64_t now) const; // Caller holds mutex_.
    MotionConfig config_;
    HandLink hand_;
    zmq::context_t context_{1};
    std::string session_, epoch_;
    std::string grasp_camera_publisher_ = "camera";
    std::atomic<bool> quit_{false};
    std::atomic<uint64_t> heartbeat_{0};
    mutable std::mutex mutex_;
    std::mutex service_mutex_;
    std::mutex stop_mutex_;
    std::future<void> protective_stop_;
    std::thread emergency_worker_;
    bool emergency_requested_ = false, emergency_confirmed_ = false;
    std::string emergency_error_;
    std::condition_variable changed_;
    DeviceState state_;
    Json arm_body_ = Json::object(), hand_body_ = Json::object();
    Json system_body_;
    bool motion_allowed_ = true;
    Joints speed_{};
    std::shared_ptr<const std::vector<JointFrame>> trajectory_;
    std::deque<JointFrame> stream_;
    uint64_t stream_first_ = 0;
    bool latest_supported_ = false, latest_mode_ = false, latest_finished_ = false;
    ServoGoal latest_goal_;
    bool streaming_ = false, stream_finished_ = false;
    uint64_t synchronized_hand_version_ = 0;
    uint64_t trajectory_id_ = 0, start_ = 0, received_ = 0, sample_ = 0, ack_ = 0;
    uint64_t status_sample_ = 0;
    uint64_t impedance_deadline_ = 0;
    bool enabled_ = false, publishing_ = false, feedback_valid_ = false;
    std::string error_, phase_ = "INIT", source_ = "NONE";
    std::thread thread_;
};
} // namespace aviator
