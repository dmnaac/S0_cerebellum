#ifndef SBUS_SBUS_PARSER_HPP
#define SBUS_SBUS_PARSER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sbus {

inline constexpr std::size_t kFrameSize = 25;
inline constexpr std::size_t kChannelCount = 16;
inline constexpr std::uint8_t kStartByte = 0x0F;
inline constexpr std::uint8_t kEndByte = 0x00;
inline constexpr std::uint16_t kMaxChannelValue = 0x07FF;

using Channels = std::array<std::uint16_t, kChannelCount>;
using RawFrame = std::array<std::uint8_t, kFrameSize>;

struct Frame {
    Channels channels{};
    bool channel17 = false;
    bool channel18 = false;
    bool frame_lost = false;
    bool failsafe = false;
};

Frame DecodeFrame(const RawFrame& raw);
RawFrame EncodeFrame(const Frame& frame);

class Parser {
public:
    std::vector<Frame> Feed(const std::uint8_t* data, std::size_t size);
    std::vector<Frame> Feed(const std::vector<std::uint8_t>& data);
    void Reset();

private:
    std::vector<std::uint8_t> buffer_;
};

}  // namespace sbus

#endif
