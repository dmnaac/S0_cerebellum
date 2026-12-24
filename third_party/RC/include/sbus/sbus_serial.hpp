#pragma once

#include <asm/termbits.h>

#include <deque>
#include <string>

#include "sbus/sbus_parser.hpp"

namespace sbus {

inline constexpr char kDefaultDevice[] = "/dev/ttyS3";

// POSIX UART receiver for standard SBUS: 100000 baud, 8 data bits, even parity,
// 2 stop bits. Restores the original port settings on close/destruction.
class SerialReceiver {
public:
    SerialReceiver() = default;
    ~SerialReceiver();

    SerialReceiver(const SerialReceiver&) = delete;
    SerialReceiver& operator=(const SerialReceiver&) = delete;

    bool open(const char* device = kDefaultDevice);
    void close();
    bool isOpen() const { return fd_ >= 0; }

    // Returns 1 when a frame is decoded, 0 on timeout, -1 on port error.
    int read(Frame& out, int timeout_ms);

    unsigned long long totalBytes() const { return total_bytes_; }
    const std::string& lastError() const { return last_error_; }

private:
    int fd_ = -1;
    termios2 original_{};
    bool have_original_ = false;
    Parser parser_;
    std::deque<Frame> pending_;
    unsigned long long total_bytes_ = 0;
    std::string last_error_;
};

}  // namespace sbus
