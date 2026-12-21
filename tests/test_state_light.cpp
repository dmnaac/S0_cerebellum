#include "drivers/state_light.hpp"

#include <cstddef>
#include <cstdint>
#include <iostream>

namespace {

using cerebellum::drivers::EncodedStateLightFrame;
using cerebellum::drivers::RgbColor;
using cerebellum::drivers::StateLight;
using cerebellum::drivers::StateLightFrame;
using cerebellum::drivers::StateLightInputs;
using cerebellum::drivers::StateLightMode;

bool expect(bool condition, const char* message) {
    if (!condition) std::cerr << "FAILED: " << message << std::endl;
    return condition;
}

bool encodedBit(const EncodedStateLightFrame& frame, size_t bit) {
    return (frame[bit / 8] & (0x80 >> (bit % 8))) != 0;
}

bool verifyPixel(const EncodedStateLightFrame& frame, size_t led, RgbColor color) {
    const uint8_t grb[3] = {color.green, color.red, color.blue};
    bool ok = true;
    for (size_t channel = 0; channel < 3; ++channel) {
        for (size_t bit = 0; bit < 8; ++bit) {
            const size_t start = led * 72 + channel * 24 + bit * 3;
            const bool one = ((grb[channel] >> (7 - bit)) & 1) != 0;
            ok &= expect(encodedBit(frame, start), "WS2812 leading high bit");
            ok &= expect(encodedBit(frame, start + 1) == one, "WS2812 payload bit");
            ok &= expect(!encodedBit(frame, start + 2), "WS2812 trailing low bit");
        }
    }
    return ok;
}

} // namespace

int main() {
    bool ok = true;

    StateLightFrame pixels{};
    for (size_t i = 0; i < pixels.size(); ++i) {
        pixels[i] = {static_cast<uint8_t>(i + 1), static_cast<uint8_t>(20 + i),
                     static_cast<uint8_t>(240 - i)};
    }
    const auto encoded = StateLight::encodeFrame(pixels);
    ok &= expect(encoded.size() == 272, "16 LED frame is 272 bytes");
    for (size_t led = 0; led < 16; ++led) {
        ok &= verifyPixel(encoded, led, pixels[led % pixels.size()]);
    }
    for (size_t i = 144; i < encoded.size(); ++i) {
        ok &= expect(encoded[i] == 0, "reset region is all zero");
    }

    StateLightInputs inputs;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Startup,
                 "missing state and safety messages select startup");

    inputs.state_received = true;
    inputs.state_fresh = true;
    inputs.safety_received = true;
    inputs.safety_fresh = true;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Ready,
                 "fresh normal state selects ready");
    inputs.in_transition = true;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Transition,
                 "state transition selects transition");
    inputs.safety_level = 1;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Warning,
                 "warning overrides transition");
    inputs.e_stop = true;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Fault,
                 "E-stop overrides warning and transition");

    inputs = {};
    inputs.state_received = true;
    inputs.state_fresh = true;
    inputs.safety_received = true;
    inputs.safety_fresh = false;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Fault,
                 "stale safety status selects fault");
    inputs.safety_fresh = true;
    inputs.state_fresh = false;
    ok &= expect(cerebellum::drivers::selectStateLightMode(inputs) == StateLightMode::Startup,
                 "stale motion state selects startup");

    using cerebellum::drivers::makeStateLightFrame;
    auto frame = makeStateLightFrame(StateLightMode::Ready, 8, true);
    for (const auto& pixel : frame) {
        ok &= expect(pixel.red == 0 && pixel.green == 8 && pixel.blue == 0,
                     "ready frame is green at configured brightness");
    }
    frame = makeStateLightFrame(StateLightMode::Warning, 8, true);
    for (const auto& pixel : frame) {
        ok &= expect(pixel.red == 8 && pixel.green == 8 && pixel.blue == 0,
                     "warning frame is yellow");
    }
    frame = makeStateLightFrame(StateLightMode::Transition, 8, true);
    for (const auto& pixel : frame) {
        ok &= expect(pixel.red == 0 && pixel.green == 0 && pixel.blue == 8,
                     "transition frame is blue");
    }
    frame = makeStateLightFrame(StateLightMode::Fault, 8, true);
    for (const auto& pixel : frame) {
        ok &= expect(pixel.red == 8 && pixel.green == 0 && pixel.blue == 0,
                     "fault frame is red");
    }
    frame = makeStateLightFrame(StateLightMode::Fault, 8, false);
    for (const auto& pixel : frame) {
        ok &= expect(pixel.red == 0 && pixel.green == 0 && pixel.blue == 0,
                     "dark blink phase turns every LED off");
    }

    using cerebellum::drivers::stateLightIlluminated;
    ok &= expect(stateLightIlluminated(StateLightMode::Startup, 499), "startup on at 499 ms");
    ok &= expect(!stateLightIlluminated(StateLightMode::Startup, 500), "startup off at 500 ms");
    ok &= expect(stateLightIlluminated(StateLightMode::Startup, 1000), "startup on at 1000 ms");
    ok &= expect(!stateLightIlluminated(StateLightMode::Warning, 250), "warning off at 250 ms");
    ok &= expect(!stateLightIlluminated(StateLightMode::Fault, 125), "fault off at 125 ms");
    ok &= expect(stateLightIlluminated(StateLightMode::Fault, 250), "fault on at 250 ms");
    ok &= expect(stateLightIlluminated(StateLightMode::Ready, 125), "ready remains illuminated");
    ok &= expect(stateLightIlluminated(StateLightMode::Transition, 500),
                 "transition remains illuminated");

    if (ok) std::cout << "State light tests passed" << std::endl;
    return ok ? 0 : 1;
}
