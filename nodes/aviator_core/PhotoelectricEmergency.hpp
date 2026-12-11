#pragma once
#include "aviator/FaultCode.hpp"
#include "motion.hpp"
#include <atomic>
#include <mutex>
#include <optional>
#include <thread>

namespace aviator {
// Sticky input evidence only. The FSM remains on its owner thread.
class PhotoelectricEmergency {
  public:
    enum class Cause {
        none,
        triggered,
        invalid_timeout,
        sample_expired,
        invalid_sample,
        receiver_failure
    };
    struct State {
        bool healthy = false, latched = false;
        std::string reason;
        uint64_t sample = 0;
        Cause cause = Cause::none;
        FaultCode faultCode() const {
            if (cause == Cause::none)
                return FaultCode::none;
            if (cause == Cause::triggered)
                return FaultCode::emergency_brake;
            if (cause == Cause::invalid_timeout || cause == Cause::sample_expired)
                return FaultCode::emergency_communication;
            return FaultCode::unmapped; // Malformed data/receiver exceptions need a defined
                                        // protocol code.
        }
        const char* causeName() const {
            switch (cause) {
            case Cause::none:
                return "none";
            case Cause::triggered:
                return "triggered";
            case Cause::invalid_timeout:
                return "invalid_timeout";
            case Cause::sample_expired:
                return "sample_expired";
            case Cause::invalid_sample:
                return "invalid_sample";
            case Cause::receiver_failure:
                return "receiver_failure";
            }
            return "unknown";
        }
    };
    explicit PhotoelectricEmergency(const MotionConfig&);
    ~PhotoelectricEmergency();
    State snapshot();

  private:
    void run();
    void latch(Cause, const std::string&);
    void expire(uint64_t now); // Caller holds mutex_.
    PhotoelectricEmergencyConfig config_;
    std::string endpoint_, clock_;
    std::atomic<bool> quit_{false};
    std::mutex mutex_;
    State state_;
    bool armed_ = false;
    uint64_t received_ = 0;
    std::optional<uint64_t> invalid_since_;
    std::thread thread_;
};
} // namespace aviator
