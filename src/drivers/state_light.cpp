#include "drivers/state_light.hpp"

#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

namespace cerebellum {
namespace drivers {

namespace {

constexpr size_t PHYSICAL_LED_COUNT = 16;
constexpr size_t RESET_BYTES = 128;
constexpr size_t DATA_BYTES = PHYSICAL_LED_COUNT * 9;
static_assert(DATA_BYTES + RESET_BYTES == std::tuple_size<EncodedStateLightFrame>::value,
              "WS2812 frame size mismatch");

RgbColor modeColor(StateLightMode mode, uint8_t brightness) {
    switch (mode) {
        case StateLightMode::Startup:
        case StateLightMode::Transition:
            return {0, 0, brightness};
        case StateLightMode::Ready:
            return {0, brightness, 0};
        case StateLightMode::Warning:
            return {brightness, brightness, 0};
        case StateLightMode::Fault:
            return {brightness, 0, 0};
    }
    return {};
}

} // namespace

StateLightMode selectStateLightMode(const StateLightInputs& inputs) {
    if (inputs.e_stop || inputs.safety_level >= 2 ||
        (inputs.safety_received && !inputs.safety_fresh)) {
        return StateLightMode::Fault;
    }
    if (inputs.safety_level >= 1) return StateLightMode::Warning;
    if (!inputs.safety_received || !inputs.state_received || !inputs.state_fresh) {
        return StateLightMode::Startup;
    }
    if (inputs.in_transition) return StateLightMode::Transition;
    return StateLightMode::Ready;
}

bool stateLightIlluminated(StateLightMode mode, int64_t elapsed_ms) {
    const int64_t elapsed = elapsed_ms < 0 ? 0 : elapsed_ms;
    switch (mode) {
        case StateLightMode::Startup:
            return (elapsed / 500) % 2 == 0;
        case StateLightMode::Warning:
            return (elapsed / 250) % 2 == 0;
        case StateLightMode::Fault:
            return (elapsed / 125) % 2 == 0;
        case StateLightMode::Ready:
        case StateLightMode::Transition:
            return true;
    }
    return false;
}

StateLightFrame makeStateLightFrame(StateLightMode mode, uint8_t brightness, bool illuminated) {
    StateLightFrame frame{};
    if (!illuminated) return frame;

    const RgbColor color = modeColor(mode, brightness);
    frame.fill(color);
    return frame;
}

StateLight::~StateLight() {
    if (fd_ >= 0) {
        allOff();
        close(fd_);
    }
}

bool StateLight::init(const std::string& device, uint32_t speed_hz) {
    fd_ = open(device.c_str(), O_RDWR);
    if (fd_ < 0) {
        std::cerr << "state_light: cannot open " << device << ": " << std::strerror(errno)
                  << std::endl;
        return false;
    }

    speed_hz_ = speed_hz;
    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    if (ioctl(fd_, SPI_IOC_WR_MODE, &mode) < 0 ||
        ioctl(fd_, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ioctl(fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz_) < 0) {
        std::cerr << "state_light: SPI configuration failed: " << std::strerror(errno) << std::endl;
        close(fd_);
        fd_ = -1;
        return false;
    }

    return allOff();
}

bool StateLight::show(const StateLightFrame& pixels) {
    if (fd_ < 0) return false;

    const EncodedStateLightFrame frame = encodeFrame(pixels);
    spi_ioc_transfer transfer{};
    transfer.tx_buf = reinterpret_cast<unsigned long>(frame.data());
    transfer.len = frame.size();
    transfer.speed_hz = speed_hz_;
    transfer.bits_per_word = 8;

    const int ret = ioctl(fd_, SPI_IOC_MESSAGE(1), &transfer);
    if (ret != static_cast<int>(frame.size())) {
        if (ret < 0) {
            std::cerr << "state_light: SPI transfer failed: " << std::strerror(errno) << std::endl;
        } else {
            std::cerr << "state_light: short SPI transfer: " << ret << " bytes" << std::endl;
        }
        return false;
    }
    return true;
}

bool StateLight::allOff() {
    const StateLightFrame off{};
    for (int i = 0; i < 3; ++i) {
        if (!show(off)) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
}

EncodedStateLightFrame StateLight::encodeFrame(const StateLightFrame& pixels) {
    EncodedStateLightFrame frame{};
    size_t bit_pos = 0;

    for (size_t led = 0; led < PHYSICAL_LED_COUNT; ++led) {
        const RgbColor& pixel = pixels[led % pixels.size()];
        const uint8_t grb[3] = {pixel.green, pixel.red, pixel.blue};
        for (uint8_t channel : grb) {
            for (int bit = 7; bit >= 0; --bit) {
                const bool one = ((channel >> bit) & 1) != 0;
                for (size_t part = 0; part < 3; ++part) {
                    if (part == 0 || (one && part == 1)) {
                        frame[(bit_pos + part) / 8] |= 0x80 >> ((bit_pos + part) % 8);
                    }
                }
                bit_pos += 3;
            }
        }
    }

    return frame;
}

} // namespace drivers
} // namespace cerebellum
