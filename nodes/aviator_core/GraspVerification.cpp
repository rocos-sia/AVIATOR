#include "GraspVerification.hpp"
#include <algorithm>
#include <vector>

namespace aviator {
namespace {
int integer(const Json& j, int maximum) {
    if (!j.is_number_integer() || j < 0 || j > maximum)
        throw std::runtime_error("invalid tactile metric");
    return j.get<int>();
}
uint64_t stamp(const Json& j) {
    if (!j.is_number_integer() || j <= 0 || j > 9007199254740991ULL)
        throw std::runtime_error("invalid tactile timestamp/sequence");
    return j.get<uint64_t>();
}
void metric(const Json& z, int count) {
    if (integer(z.at("points"), count) != count)
        throw std::runtime_error("wrong tactile point count");
    const auto active = integer(z.at("active_points"), count);
    const auto sum = integer(z.at("sum"), count * 4095);
    const auto peak = integer(z.at("peak"), 4095);
    if (sum < peak || sum > count * peak || sum < active * 100 || (!active && peak >= 100) ||
        (active && peak < 100))
        throw std::runtime_error("inconsistent tactile metrics");
}
} // namespace
void GraspVerification::configure(const YAML::Node& node) {
    if (!node)
        return;
    if (!node.IsMap())
        throw std::runtime_error("grasp_verification must be a map");
    const std::vector<std::string> keys = {"timeout_ms",   "stable_ms",     "freshness_ms",
                                           "palm_points",  "palm_sum",      "palm_peak",
                                           "finger_count", "finger_points", "finger_sum"};
    for (const auto& entry : node)
        if (std::find(keys.begin(), keys.end(), entry.first.as<std::string>()) == keys.end())
            throw std::runtime_error("Unknown grasp_verification setting: " +
                                     entry.first.as<std::string>());
    auto setting = [&](const char* key, int fallback, int low, int high) {
        const int v = node[key] ? node[key].as<int>() : fallback;
        if (v < low || v > high)
            throw std::runtime_error(std::string("Invalid grasp_verification.") + key);
        return v;
    };
    timeout_ = 1000ULL * setting("timeout_ms", 3000, 1000, 30000);
    stable_ = 1000ULL * setting("stable_ms", 600, 400, 5000);
    freshness_ = 1000ULL * setting("freshness_ms", 500, 200, 500);
    if (stable_ >= timeout_)
        throw std::runtime_error("grasp stable_ms must be less than timeout_ms");
    palm_points_ = setting("palm_points", 20, 0, 112);
    palm_sum_ = setting("palm_sum", 10000, 0, 112 * 4095);
    palm_peak_ = setting("palm_peak", 500, 0, 4095);
    finger_count_ = setting("finger_count", 2, 0, 3);
    if (finger_count_ == 1)
        throw std::runtime_error("Invalid grasp_verification.finger_count: expected 0, 2 or 3");
    finger_points_ = setting("finger_points", 8, 1, 185);
    finger_sum_ = setting("finger_sum", 2000, 1, 185 * 4095);
}
void GraspVerification::reset() {
    phase_ = "idle";
    began_ = since_ = through_ = 0;
    stamps_ = sequences_ = {};
    reasons_ = {};
    sides_ = Json::object();
    seen_stamps_ = seen_sequences_ = {};
    action_.clear();
    session_.clear();
    mode_ = -1;
    contact_evidence_ = {};
    contact_failure_ = false;
}
void GraspVerification::begin(uint64_t now, const std::string& action) {
    reset();
    began_ = now;
    action_ = action;
    phase_ = "waiting";
    reasons_ = {"awaiting new grasp feedback", "awaiting new grasp feedback"};
}
void GraspVerification::observe(const Message& m, uint64_t now, bool command_matches,
                                const std::array<std::string, 2>& health) {
    if (!waiting())
        return;
    poll(now);
    if (!waiting())
        return;
    if (session_ != m.header.session_id) {
        session_ = m.header.session_id;
        since_ = through_ = 0;
        stamps_ = sequences_ = {};
        seen_stamps_ = seen_sequences_ = {};
    }
    contact_evidence_ = {};
    std::array<uint64_t, 2> stamps{}, sequences{};
    bool good = true;
    bool simulated = false;
    try {
        if (m.body.contains("simulated") && !m.body.at("simulated").is_boolean())
            throw std::runtime_error("invalid simulated marker");
        simulated = m.body.value("simulated", false);
        if (mode_ < 0)
            mode_ = simulated ? 1 : 0;
        if (mode_ != int(simulated))
            throw std::runtime_error("hand backend changed during grasp");
        if (!command_matches)
            throw std::runtime_error("current final close command not acknowledged");
    } catch (const std::exception& e) {
        reasons_ = {e.what(), e.what()};
        since_ = through_ = 0;
        return;
    }
    for (int i = 0; i < 2; ++i) {
        const char* side = i ? "right" : "left";
        reasons_[i].clear();
        sides_[side] = Json::object();
        try {
            if (!health[i].empty())
                throw std::runtime_error(health[i]);
            const auto& hand = m.body.at("hands").at(side);
            const auto measured = stamp(hand.at("sample_mono_us"));
            if (measured <= began_ || measured > now || now - measured >= freshness_)
                throw std::runtime_error("awaiting fresh position feedback after final close");
            if (simulated) {
                const auto source = hand.value("position_source", "");
                if (source != "simulated" && source != "mujoco_joint_position")
                    throw std::runtime_error(
                        "simulated marker conflicts with hand feedback source");
                continue;
            }
            const auto& tactile = hand.at("tactile");
            if (tactile.at("valid") != true || tactile.at("point_threshold") != 100)
                throw std::runtime_error("tactile unavailable/invalid: " +
                                         tactile.value("error", ""));
            stamps[i] = stamp(tactile.at("sample_mono_us"));
            sequences[i] = stamp(tactile.at("sequence"));
            if (stamps[i] <= began_ || stamps[i] > now || now - stamps[i] >= freshness_)
                throw std::runtime_error("tactile stale or predates this verification");
            if (stamps[i] < seen_stamps_[i] || sequences[i] < seen_sequences_[i] ||
                ((stamps[i] == seen_stamps_[i]) != (sequences[i] == seen_sequences_[i])))
                throw std::runtime_error("tactile sample/sequence regressed or was restamped");
            seen_stamps_[i] = stamps[i];
            seen_sequences_[i] = sequences[i];
            const auto& zones = tactile.at("zones");
            const auto& palm = zones.at("palm");
            metric(palm, 112);
            int fingers = 0;
            for (const char* name : {"index", "middle", "ring"}) {
                const auto& z = zones.at(name);
                metric(z, 185);
                if (z.at("active_points") >= finger_points_ && z.at("sum") >= finger_sum_)
                    ++fingers;
            }
            sides_[side] = {{"palm", palm},
                            {"contact_fingers", fingers},
                            {"sample_mono_us", stamps[i]},
                            {"sequence", sequences[i]}};
            contact_evidence_[i] = true;
            // Metrics remain required and valid; zero disables only the corresponding minimum.
            if (palm.at("active_points") < palm_points_ || palm.at("sum") < palm_sum_ ||
                palm.at("peak") < palm_peak_)
                throw std::runtime_error("insufficient palm contact");
            if (fingers < finger_count_)
                throw std::runtime_error("fewer than required fingers in contact");
        } catch (const std::exception& e) {
            reasons_[i] = e.what();
            good = false;
        }
    }
    if (!good) {
        since_ = through_ = 0;
        return;
    }
    if (simulated) {
        phase_ = "simulated";
        return;
    }
    // Only a pair of new physical samples can advance the shared stable window.
    if (stamps[0] <= stamps_[0] || stamps[1] <= stamps_[1])
        return;
    if ((stamps_[0] && stamps[0] - stamps_[0] >= freshness_) ||
        (stamps_[1] && stamps[1] - stamps_[1] >= freshness_))
        since_ = 0;
    stamps_ = stamps;
    sequences_ = sequences;
    if (!since_)
        since_ = std::max(stamps[0], stamps[1]);
    through_ = std::min(stamps[0], stamps[1]);
    if (through_ >= since_ && through_ - since_ >= stable_)
        phase_ = "verified";
}
void GraspVerification::poll(uint64_t now) {
    if (!waiting())
        return;
    if (now < began_ || now - began_ >= timeout_) {
        contact_failure_ = now >= began_ && mode_ == 0;
        for (int i = 0; i < 2; ++i)
            contact_failure_ = contact_failure_ && contact_evidence_[i] && seen_stamps_[i] &&
                               now >= seen_stamps_[i] && now - seen_stamps_[i] < freshness_;
        phase_ = "failed";
        return;
    }
    for (int i = 0; i < 2; ++i)
        if (seen_stamps_[i] && (now < seen_stamps_[i] || now - seen_stamps_[i] >= freshness_)) {
            since_ = through_ = 0;
            reasons_[i] = "tactile feedback stale";
        }
}
std::string GraspVerification::failure() const {
    if (phase_ != "failed")
        return {};
    std::string result = "Grasp verification failed (" + std::to_string(timeout_ / 1000) + " ms)";
    for (int i = 0; i < 2; ++i) {
        const char* side = i ? "right" : "left";
        result += std::string("; ") + side + ": " +
                  (reasons_[i].empty() ? "bilateral stable window incomplete" : reasons_[i]);
        if (sides_.contains(side))
            result += " " + sides_.at(side).dump();
    }
    return result;
}
Json GraspVerification::status() const {
    auto sides = sides_;
    for (int i = 0; i < 2; ++i)
        sides[i ? "right" : "left"]["reason"] = reasons_[i];
    return {{"phase", phase_},
            {"action_id", action_},
            {"started_mono_us", began_},
            {"thresholds",
             {{"finger_count", finger_count_},
              {"palm_points", palm_points_},
              {"palm_sum", palm_sum_},
              {"palm_peak", palm_peak_},
              {"finger_points", finger_points_},
              {"finger_sum", finger_sum_},
              {"stable_ms", stable_ / 1000},
              {"freshness_ms", freshness_ / 1000},
              {"timeout_ms", timeout_ / 1000}}},
            {"stable_ms", since_ && through_ >= since_ ? (through_ - since_) / 1000 : 0},
            {"timeout_ms", timeout_ / 1000},
            {"hands", sides}};
}
} // namespace aviator
