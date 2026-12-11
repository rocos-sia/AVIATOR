#pragma once
#include "motion.hpp"
#include <yaml-cpp/yaml.h>

namespace aviator {
// Physical grasp admission only. ACK completion and device health keep their own clocks.
class GraspVerification {
  public:
    void configure(const YAML::Node&);
    void begin(uint64_t now, const std::string& action);
    void reset();
    void observe(const Message&, uint64_t now, bool command_matches,
                 const std::array<std::string, 2>& health);
    void poll(uint64_t now);
    bool done() const { return phase_ == "verified" || phase_ == "simulated"; }
    bool verified() const { return phase_ == "verified"; }
    bool waiting() const { return phase_ == "waiting"; }
    std::string failure() const;
    bool contactNotConfirmed() const { return phase_ == "failed" && contact_failure_; }
    Json status() const;

  private:
    uint64_t timeout_ = 3000000, stable_ = 600000, freshness_ = 500000;
    int palm_points_ = 20, palm_sum_ = 10000, palm_peak_ = 500;
    int finger_count_ = 2, finger_points_ = 8, finger_sum_ = 2000;
    uint64_t began_ = 0, since_ = 0, through_ = 0;
    std::array<uint64_t, 2> stamps_{}, sequences_{};
    std::array<uint64_t, 2> seen_stamps_{}, seen_sequences_{};
    std::array<std::string, 2> reasons_{};
    Json sides_ = Json::object();
    std::string phase_ = "idle", action_, session_;
    int mode_ = -1; // Bind real/simulated for this attempt; missing marker means real.
    std::array<bool, 2> contact_evidence_{};
    bool contact_failure_ = false;
};
} // namespace aviator
