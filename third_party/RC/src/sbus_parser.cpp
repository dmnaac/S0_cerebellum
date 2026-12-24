#include "sbus/sbus_parser.hpp"

#include <algorithm>
#include <stdexcept>

namespace sbus {
namespace {

constexpr std::uint8_t kChannel17Flag = 1U << 0;
constexpr std::uint8_t kChannel18Flag = 1U << 1;
constexpr std::uint8_t kFrameLostFlag = 1U << 2;
constexpr std::uint8_t kFailsafeFlag = 1U << 3;

}  // namespace

Frame DecodeFrame(const RawFrame& raw) {
    if (raw.front() != kStartByte) {
        throw std::invalid_argument("invalid SBUS start byte");
    }
    if (raw.back() != kEndByte) {
        throw std::invalid_argument("invalid SBUS end byte");
    }

    Frame frame{};
    for (std::size_t channel = 0; channel < kChannelCount; ++channel) {
        std::uint16_t value = 0;
        for (std::size_t bit = 0; bit < 11; ++bit) {
            const std::size_t payload_bit = channel * 11 + bit;
            const std::size_t byte_index = 1 + payload_bit / 8;
            const std::size_t bit_index = payload_bit % 8;
            value |= static_cast<std::uint16_t>(
                ((raw[byte_index] >> bit_index) & 1U) << bit);
        }
        frame.channels[channel] = value;
    }

    const std::uint8_t flags = raw[23];
    frame.channel17 = (flags & kChannel17Flag) != 0;
    frame.channel18 = (flags & kChannel18Flag) != 0;
    frame.frame_lost = (flags & kFrameLostFlag) != 0;
    frame.failsafe = (flags & kFailsafeFlag) != 0;
    return frame;
}

RawFrame EncodeFrame(const Frame& frame) {
    RawFrame raw{};
    raw.front() = kStartByte;
    raw.back() = kEndByte;

    for (std::size_t channel = 0; channel < kChannelCount; ++channel) {
        const std::uint16_t value = frame.channels[channel];
        if (value > kMaxChannelValue) {
            throw std::invalid_argument("SBUS channel value exceeds 11 bits");
        }
        for (std::size_t bit = 0; bit < 11; ++bit) {
            if ((value & (static_cast<std::uint16_t>(1U) << bit)) == 0) {
                continue;
            }
            const std::size_t payload_bit = channel * 11 + bit;
            const std::size_t byte_index = 1 + payload_bit / 8;
            const std::size_t bit_index = payload_bit % 8;
            raw[byte_index] |= static_cast<std::uint8_t>(1U << bit_index);
        }
    }

    raw[23] = static_cast<std::uint8_t>(
        (frame.channel17 ? kChannel17Flag : 0) |
        (frame.channel18 ? kChannel18Flag : 0) |
        (frame.frame_lost ? kFrameLostFlag : 0) |
        (frame.failsafe ? kFailsafeFlag : 0));
    return raw;
}

std::vector<Frame> Parser::Feed(const std::uint8_t* data, std::size_t size) {
    if (size == 0) {
        return {};
    }
    if (data == nullptr) {
        throw std::invalid_argument("SBUS input data is null");
    }

    buffer_.insert(buffer_.end(), data, data + size);
    std::vector<Frame> frames;

    while (buffer_.size() >= kFrameSize) {
        if (buffer_.front() != kStartByte || buffer_[kFrameSize - 1] != kEndByte) {
            buffer_.erase(buffer_.begin());
            continue;
        }

        RawFrame raw{};
        std::copy_n(buffer_.begin(), kFrameSize, raw.begin());
        frames.push_back(DecodeFrame(raw));
        buffer_.erase(buffer_.begin(), buffer_.begin() + kFrameSize);
    }
    return frames;
}

std::vector<Frame> Parser::Feed(const std::vector<std::uint8_t>& data) {
    return Feed(data.data(), data.size());
}

void Parser::Reset() {
    buffer_.clear();
}

}  // namespace sbus
