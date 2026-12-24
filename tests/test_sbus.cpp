#include "sbus/sbus_parser.hpp"
#include "sbus/sbus_serial.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) std::cerr << "FAILED: " << message << std::endl;
    return condition;
}

bool throwsInvalidArgument(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const std::invalid_argument&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

void appendFrame(std::vector<std::uint8_t>& stream, const sbus::RawFrame& raw) {
    stream.insert(stream.end(), raw.begin(), raw.end());
}

} // namespace

int main() {
    bool ok = true;

    sbus::RawFrame all_max{};
    all_max.front() = sbus::kStartByte;
    std::fill(all_max.begin() + 1, all_max.begin() + 23, 0xFF);
    const sbus::Frame decoded_max = sbus::DecodeFrame(all_max);
    sbus::Channels expected_max{};
    expected_max.fill(sbus::kMaxChannelValue);
    ok &= expect(decoded_max.channels == expected_max, "all-ones payload decodes to 2047 on all 16 channels");

    sbus::Frame expected{};
    expected.channels = {0, 1, 172, 173, 991, 992, 993, 1810,
                         1811, 2046, 2047, 42, 512, 1023, 1024, 1365};
    expected.channel17 = true;
    expected.failsafe = true;
    const sbus::RawFrame raw = sbus::EncodeFrame(expected);
    const sbus::Frame roundtrip = sbus::DecodeFrame(raw);
    ok &= expect(roundtrip.channels == expected.channels &&
                 roundtrip.channel17 && !roundtrip.channel18 &&
                 !roundtrip.frame_lost && roundtrip.failsafe,
                 "encode/decode round trip preserves channels and flags");

    sbus::Parser parser;
    std::vector<std::uint8_t> stream{0x55, 0xAA, 0x01};
    appendFrame(stream, raw);
    std::vector<sbus::Frame> decoded;
    for (std::uint8_t byte : stream) {
        auto frames = parser.Feed(&byte, 1);
        decoded.insert(decoded.end(), frames.begin(), frames.end());
    }
    ok &= expect(decoded.size() == 1 && decoded[0].channels == expected.channels,
                 "byte-by-byte stream skips leading noise and decodes one frame");

    sbus::RawFrame bad_end = raw;
    bad_end.back() = 0x55;
    parser.Reset();
    std::vector<std::uint8_t> resync_stream;
    appendFrame(resync_stream, bad_end);
    appendFrame(resync_stream, raw);
    decoded = parser.Feed(resync_stream);
    ok &= expect(decoded.size() == 1 && decoded[0].channels == expected.channels,
                 "parser resynchronizes after bad end byte");

    ok &= expect(throwsInvalidArgument([&]() { sbus::DecodeFrame(sbus::RawFrame{}); }),
                 "decode rejects invalid start byte");
    ok &= expect(throwsInvalidArgument([&]() {
                     sbus::Frame f{};
                     f.channels[3] = 2048;
                     (void)sbus::EncodeFrame(f);
                 }),
                 "encode rejects channel value above 11 bits");
    ok &= expect(throwsInvalidArgument([&]() { parser.Feed(nullptr, 1); }),
                 "parser rejects null data with non-zero size");

    ok &= expect(std::string(sbus::kDefaultDevice) == "/dev/ttyS3", "default RC serial device is /dev/ttyS3");
    sbus::SerialReceiver receiver;
    ok &= expect(!receiver.open("/dev/nonexistent_sbus_port"), "open fails cleanly for missing device");
    ok &= expect(!receiver.isOpen(), "receiver is closed after failed open");
    sbus::Frame dummy{};
    ok &= expect(receiver.read(dummy, 0) == -1, "read on closed receiver returns error");

    if (ok) std::cout << "test_sbus passed" << std::endl;
    return ok ? 0 : 1;
}
