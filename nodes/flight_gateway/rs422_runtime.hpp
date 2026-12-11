#pragma once
#include "config.hpp"
#include "protocol.hpp"
#include "rs422.hpp"
#include "runtime.hpp"
namespace flight_gateway {
void runRs422(const Config&, int signals_fd);
// Adds only fresh, validated business feedback; default fields remain explicitly unknown.
void populateTelemetry(rs422::Uplink&, const aviator::Message&, uint64_t now);
// Independent visual measurement; never clamped to the command travel range.
class CameraTelemetry {
  public:
    CameraTelemetry(std::string clock, std::string camera_id = "cockpit",
                    std::string publisher = "camera");
    bool accept(const aviator::Message&, uint64_t now);
    void populate(rs422::Uplink&, uint64_t now) const;

  private:
    std::string camera_id_, publisher_;
    aviator::InputGuard guard_;
    uint64_t sample_ = 0;
    int16_t roll_ = rs422::invalid_position, pitch_ = rs422::invalid_position;
};
// X1 reporting only: debounce invalid notifications for 500 ms. Core emergency
// handling remains independent and never uses this held telemetry value.
class PhotoelectricTelemetry {
  public:
    explicit PhotoelectricTelemetry(std::string clock,
                                    std::string publisher = "aviator_photoelectric");
    bool accept(const aviator::Message&, uint64_t now);
    void populate(rs422::Uplink&, uint64_t now) const;

  private:
    std::string publisher_;
    aviator::InputGuard guard_;
    uint64_t sample_ = 0;
    std::optional<uint64_t> invalid_since_;
    int value_ = -1;
    uint8_t brake_ = rs422::unknown;
};
} // namespace flight_gateway
