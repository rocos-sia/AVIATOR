#include "GraspVerification.hpp"
#include "HandControl.hpp"
#include <fstream>
#include <iostream>
using namespace aviator;
static void check(bool ok, const char* reason) { if (!ok) throw std::runtime_error(reason); }
static Message sample(uint64_t time, uint64_t sequence) {
    auto m = motionMessage(Topic::hand_state, "rh56ftp_hand", "hand-session", sequence);
    m.header.sample_mono_us = time;
    m.body["simulated"] = false;
    for (const char* side : {"left", "right"}) {
        Json zones;
        zones["palm"] = {{"points", 112}, {"active_points", 36}, {"sum", 23300}, {"peak", 1480}};
        for (const char* name : {"index", "middle", "ring", "little"})
            zones[name] = {{"points", 185}, {"active_points", 10}, {"sum", 4400}, {"peak", 820}};
        m.body["hands"][side] = {{"sample_mono_us", time}, {"position_source", "angle_act_register"},
            {"tactile", {{"valid", true}, {"sample_mono_us", time}, {"sequence", sequence},
                         {"point_threshold", 100}, {"zones", zones}}}};
    }
    return m;
}
int main() try {
    constexpr uint64_t start = 10000000;
    for (const char* config : {"{enabled: false}", "{timeout_ms: 600}", "{stable_ms: 3000}",
                              "{freshness_ms: 501}", "{finger_count: 1}", "{palm_points: 0}",
                              "{timeout_ms: invalid}", "{stable_ms: true}", "{palm_sum: null}"}) {
        bool rejected = false;
        try { GraspVerification v; v.configure(YAML::Load(config)); }
        catch (const std::exception&) { rejected = true; }
        check(rejected, "invalid/disabled verification config accepted");
    }
    // Normal real grasp needs four NEW pairs spanning 600 ms, not envelope repeats.
    GraspVerification normal; normal.begin(start, "action");
    for (int i = 0; i < 4; ++i) {
        auto t = start + 10000 + i * 200000;
        normal.observe(sample(t, i + 1), t, true, {});
        check(normal.verified() == (i == 3), "wrong stable window");
    }
    for (const char* side : {"left", "right", "both"}) {
        GraspVerification v; v.begin(start, "action");
        for (int i = 1; i < 15; ++i) {
            auto t = start + i * 200000; auto m = sample(t, i);
            for (const char* s : {"left", "right"}) if (std::string(side) == "both" || std::string(side) == s)
                m.body["hands"][s]["tactile"]["zones"]["palm"] =
                    {{"points", 112}, {"active_points", 0}, {"sum", 0}, {"peak", 0}};
            v.observe(m, t, true, {}); check(!v.done(), "empty hand admitted");
        }
        v.poll(start + 3000000); check(!v.failure().empty(), "missing grasp timeout");
        check(v.failure().find(std::string(side) == "both" ? "left" : side) != std::string::npos, "missing side reason");
    }
    // Malformed/unsupported/missing/stale/future/restamped data fail closed.
    for (int kind = 0; kind < 13; ++kind) {
        GraspVerification v; v.begin(start, "action");
        for (int i = 1; i < 15; ++i) {
            auto t = start + i * 200000; auto m = sample(t, i);
            auto& h = m.body["hands"]["right"]; auto& a = h["tactile"];
            if (kind == 0) h.erase("tactile");
            if (kind == 1) a["valid"] = false;
            if (kind == 2) a["sample_mono_us"] = start - 1;
            if (kind == 3) a["sample_mono_us"] = t + 1;
            if (kind == 4) a["sequence"] = 1; // Fresh stamp on the same sample.
            if (kind == 5) a["sample_mono_us"] = start + 200000; // Frozen sample, advancing sequence.
            if (kind == 6) a["zones"]["palm"]["peak"] = 5000;
            if (kind == 7) a["zones"]["palm"]["active_points"] = true;
            if (kind == 8) a["zones"]["palm"]["points"] = 224;
            if (kind == 9) for (const char* f : {"middle", "ring", "little"})
                a["zones"][f] = {{"points", 185}, {"active_points", 0}, {"sum", 0}, {"peak", 0}};
            if (kind == 10) m.body["simulated"] = "true";
            if (kind == 11) { a["sequence"] = 1; a["sample_mono_us"] = start + 200000; }
            v.observe(m, t, kind != 12, {});
            check(!v.done(), "bad sample admitted");
        }
        v.poll(start + 3000000); check(!v.failure().empty(), "invalid data did not fail");
    }
    // Alternating hands cannot accumulate independent historical successes.
    GraspVerification alternating; alternating.begin(start, "action");
    for (int i = 1; i < 15; ++i) {
        auto t = start + i * 200000; auto m = sample(t, i);
        m.body["hands"][i % 2 ? "left" : "right"]["tactile"]["valid"] = false;
        alternating.observe(m, t, true, {}); check(!alternating.done(), "alternating contact admitted");
    }
    // A gap, a fault or a publisher restart resets the shared stable window.
    for (int kind = 0; kind < 3; ++kind) {
        GraspVerification v; v.begin(start, "action");
        for (int i = 1; i < 6; ++i) {
            auto t = start + i * 200000 + (kind == 0 && i >= 3 ? 600000 : 0);
            auto m = sample(t, i);
            if (kind == 2 && i >= 3) m.header.session_id = "restarted";
            v.observe(m, t, true, kind == 1 && i == 3
                ? std::array<std::string, 2>{"", "device error"} : std::array<std::string, 2>{});
            check(!v.done(), "interrupted window admitted too early");
        }
    }
    // Explicit simulated hands still need current ACK, both fresh sides and matching sources.
    for (bool mujoco : {false, true}) {
        GraspVerification v; v.begin(start, "action");
        auto m = sample(start + 10000, 1); m.body["simulated"] = true;
        for (auto& hand : m.body["hands"]) {
            hand["position_source"] = mujoco ? "mujoco_joint_position" : "simulated";
            hand.erase("tactile");
        }
        v.observe(m, start + 10000, false, {}); check(!v.done(), "simulation skipped ACK");
        v.observe(m, start + 10000, true, {}); check(v.done() && !v.verified(), "simulation not explicitly skipped");
    }
    GraspVerification switched; switched.begin(start, "action");
    switched.observe(sample(start + 1, 1), start + 1, true, {});
    auto fake = sample(start + 200000, 2); fake.body["simulated"] = true;
    for (auto& hand : fake.body["hands"]) hand["position_source"] = "simulated";
    switched.observe(fake, start + 200000, true, {}); check(!switched.done(), "real changed to fake mid-grasp");
    normal.begin(start + 4000000, "new-action"); check(!normal.done(), "previous success reused");

    // Production HandControl binding: wrong session/epoch/action/endpoint ACK cannot admit contact.
    const auto path = std::filesystem::temp_directory_path() / ("grasp-" + new_session_id() + ".yaml");
    struct Cleanup { std::filesystem::path path; ~Cleanup() { std::filesystem::remove(path); } } cleanup{path};
    std::ofstream(path) << "core_hand:\n  enabled: true\n  publisher_id: rh56ftp_hand\n  close:\n    left: [0.5,0,0,0,0,0]\n    right: [0.5,0,0,0,0,0]\n";
    for (int bad = 0; bad < 5; ++bad) {
        HandControl h; h.configure(path); h.request(true, start); h.beginGraspVerification(start);
        for (int i = 1; i < 6; ++i) {
            auto t = start + i * 200000;
            auto cmd = *h.command(t, t, "core-session"); auto m = sample(t + 1, i);
            m.body["feedback_only"] = false; m.body["command_valid"] = true;
            m.body["accepted_command"] = {{"publisher_id", "aviator_core"}, {"session_id", "core-session"},
                {"control_epoch", cmd.body["control_epoch"]}, {"action_id", cmd.body["action_id"]},
                {"sequence", cmd.header.sequence}, {"sample_mono_us", cmd.header.sample_mono_us}};
            if (bad == 1) m.body["accepted_command"]["session_id"] = "old";
            if (bad == 2) m.body["accepted_command"]["control_epoch"] = "old";
            if (bad == 3) m.body["accepted_command"]["action_id"] = "old";
            if (bad == 4) m.body["accepted_command"]["sequence"] = 0;
            for (auto& hand : m.body["hands"]) {
                hand["valid"] = true; hand["drive_position_normalized"] = {.5, .2, .1, .1, .1, .1};
            }
            h.receive(m, t + 1, "core-session");
        }
        check(h.graspVerification().verified() == (bad == 0), "ACK binding failed");
    }
    std::cout << "grasp verification passed\n";
    return 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
