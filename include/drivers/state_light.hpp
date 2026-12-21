#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace cerebellum {
namespace drivers {

struct RgbColor {
    uint8_t red = 0;
    uint8_t green = 0;
    uint8_t blue = 0;
};

using StateLightFrame = std::array<RgbColor, 8>;
using EncodedStateLightFrame = std::array<uint8_t, 272>;

enum class StateLightMode {
    Startup,
    Ready,
    Transition,
    Warning,
    Fault,
};

struct StateLightInputs {
    bool state_received = false;
    bool state_fresh = false;
    bool in_transition = false;
    bool safety_received = false;
    bool safety_fresh = false;
    int safety_level = 0;
    bool e_stop = false;
};

StateLightMode selectStateLightMode(const StateLightInputs& inputs);
bool stateLightIlluminated(StateLightMode mode, int64_t elapsed_ms);
StateLightFrame makeStateLightFrame(StateLightMode mode, uint8_t brightness, bool illuminated);

class StateLight {
public:
    StateLight() = default;
    ~StateLight();

    StateLight(const StateLight&) = delete;
    StateLight& operator=(const StateLight&) = delete;

    bool init(const std::string& device, uint32_t speed_hz);
    bool show(const StateLightFrame& pixels);
    bool allOff();

    static EncodedStateLightFrame encodeFrame(const StateLightFrame& pixels);

private:
    int fd_ = -1;
    uint32_t speed_hz_ = 2400000;
};

} // namespace drivers
} // namespace cerebellum
