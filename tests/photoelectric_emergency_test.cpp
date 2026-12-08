#include "PhotoelectricEmergency.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace aviator;
using namespace std::chrono_literals;
void check(bool ok, const char* reason) { if (!ok) throw std::runtime_error(reason); }
int main() try {
    zmq::context_t context(1);
    zmq::socket_t pub(context, zmq::socket_type::pub);
    configure(pub, {256, 256, 0}); pub.bind("tcp://127.0.0.1:*");
    MotionConfig config;
    config.subscribe = pub.get(zmq::sockopt::last_endpoint);
    config.photoelectric.enabled = true;
    check(config.photoelectric.timeout_us == 500000, "default timeout is not 500 ms");
    for (const std::string mode : {"zero", "invalid", "invalid_silence", "recovery", "timeout",
                                   "same_sample", "startup_zero", "bad_value"}) {
        PhotoelectricEmergency input(config);
        std::this_thread::sleep_for(100ms);
        check(!input.snapshot().healthy && !input.snapshot().latched, "startup allowed without evidence");
        check(input.snapshot().faultCode() == FaultCode::none, "startup has a fault code");
        auto m = motionMessage(Topic::photoelectric_state, "aviator_photoelectric", "test-instance", 1);
        m.body = {{"channel", "X1"}, {"value", 1}};
        auto send = [&] { publishMessage(pub, m); std::this_thread::sleep_for(5ms); };
        m.header.publisher_id = "wrong"; send();
        check(!input.snapshot().healthy, "wrong publisher accepted");
        m.header.publisher_id = "aviator_photoelectric";
        if (std::string(mode) == "startup_zero") m.body["value"] = 0;
        send();
        if (std::string(mode) != "startup_zero") {
            check(input.snapshot().healthy, "fresh 1 not accepted");
            m.body["value"] = 0; send(); // Duplicate sequence must not trigger.
            check(!input.snapshot().latched, "duplicate sequence accepted");
            m.body["value"] = 1;
            ++m.header.sequence;
            if (std::string(mode) == "zero") {
                m.body["value"] = 0;
                publishMessage(pub, m);
                ++m.header.sequence; m.body["value"] = 1; send();
            } else if (mode == "invalid" || mode == "invalid_silence" || mode == "recovery") {
                std::this_thread::sleep_for(100ms); // Last real sample predates invalid notification.
                m.header.valid = false; send();
                check(input.snapshot().healthy && !input.snapshot().latched, "single invalid latched");
                auto began = monotonic_us();
                while (monotonic_us() - began < 420000) {
                    if (mode != "invalid_silence") { ++m.header.sequence; send(); }
                    else std::this_thread::sleep_for(5ms);
                    check(input.snapshot().healthy && !input.snapshot().latched,
                          "invalid grace shortened by old sample or repeated invalids");
                }
                if (mode == "recovery") {
                    m.header.valid = true; m.header.sample_mono_us = monotonic_us();
                    ++m.header.sequence; send();
                    std::this_thread::sleep_for(100ms);
                    check(input.snapshot().healthy, "recovery did not clear invalid timer");
                    m.header.valid = false; ++m.header.sequence; send();
                    std::this_thread::sleep_for(250ms);
                    check(input.snapshot().healthy, "second invalid reused first deadline");
                    // A genuine zero still bypasses the invalid grace period.
                    m.header.valid = true; m.body["value"] = 0;
                    m.header.sample_mono_us = monotonic_us(); ++m.header.sequence; send();
                } else {
                    std::this_thread::sleep_for(100ms);
                }
            } else if (std::string(mode) == "bad_value") {
                m.body["value"] = true; send();
            } else {
                for (int i = 0; i < 110; ++i) {
                    if (std::string(mode) == "same_sample") { ++m.header.sequence; send(); }
                    else std::this_thread::sleep_for(5ms);
                }
            }
        }
        check(input.snapshot().latched && !input.snapshot().healthy, "emergency not latched");
        const auto latched = input.snapshot();
        const bool triggered = mode == "zero" || mode == "startup_zero" || mode == "recovery";
        const auto cause = triggered ? PhotoelectricEmergency::Cause::triggered :
            (mode == "invalid" || mode == "invalid_silence") ? PhotoelectricEmergency::Cause::invalid_timeout :
            mode == "bad_value" ? PhotoelectricEmergency::Cause::invalid_sample : PhotoelectricEmergency::Cause::sample_expired;
        check(latched.cause == cause, "incorrect structured optical cause");
        check(latched.faultCode() == (triggered ? FaultCode::emergency_brake :
              mode == "bad_value" ? FaultCode::unmapped : FaultCode::emergency_communication),
              "invalid input reported as physical brake trigger");
        m.body["value"] = 1; m.header.valid = true; ++m.header.sequence;
        m.header.sample_mono_us = monotonic_us(); send();
        // Neither recovery nor a later zero can replace the first cause/code.
        m.body["value"] = 0; ++m.header.sequence; send();
        check(input.snapshot().latched && input.snapshot().reason == latched.reason &&
              input.snapshot().cause == cause && input.snapshot().faultCode() == latched.faultCode(),
              "later input changed emergency diagnostic");
    }
    std::cout << "PASS photoelectric startup, identity, zero burst, invalid, stale, sticky latch\n";
    return 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
