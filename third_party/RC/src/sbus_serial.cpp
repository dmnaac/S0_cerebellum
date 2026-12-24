#include "sbus/sbus_serial.hpp"

#include <asm/termbits.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <system_error>
#include <sys/ioctl.h>
#include <unistd.h>

namespace sbus {
namespace {

constexpr int kMaxBufferBytes = 512;

}  // namespace

SerialReceiver::~SerialReceiver() {
    close();
}

bool SerialReceiver::open(const char* device) {
    close();
    last_error_.clear();
    if (device == nullptr || device[0] == '\0') {
        last_error_ = "empty serial device path";
        return false;
    }

    fd_ = ::open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        last_error_ = std::string("cannot open ") + device + ": " + std::strerror(errno);
        return false;
    }

    if (ioctl(fd_, TCGETS2, &original_) != 0) {
        last_error_ = std::string("TCGETS2 failed: ") + std::strerror(errno);
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    have_original_ = true;

    termios2 settings = original_;
    settings.c_iflag &= ~(IGNBRK | BRKINT | IGNPAR | PARMRK | ISTRIP | INLCR |
                          IGNCR | ICRNL | IXON | IXOFF | IXANY);
    settings.c_oflag &= ~OPOST;
    settings.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    settings.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB | CBAUD | CRTSCTS);
    settings.c_cflag |= BOTHER | CS8 | PARENB | CSTOPB | CLOCAL | CREAD;
    settings.c_iflag |= INPCK;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    settings.c_ispeed = 100000;
    settings.c_ospeed = 100000;

    if (ioctl(fd_, TCSETS2, &settings) != 0) {
        last_error_ = std::string("TCSETS2 failed: ") + std::strerror(errno);
        close();
        return false;
    }
    if (ioctl(fd_, TCFLSH, TCIFLUSH) != 0) {
        last_error_ = std::string("TCFLSH failed: ") + std::strerror(errno);
        close();
        return false;
    }
    return true;
}

void SerialReceiver::close() {
    if (fd_ >= 0) {
        if (have_original_) {
            ioctl(fd_, TCSETS2, &original_);
        }
        ::close(fd_);
        fd_ = -1;
    }
    have_original_ = false;
    parser_.Reset();
    pending_.clear();
}

int SerialReceiver::read(Frame& out, int timeout_ms) {
    if (!pending_.empty()) {
        out = pending_.front();
        pending_.pop_front();
        return 1;
    }
    if (fd_ < 0) {
        last_error_ = "serial port is not open";
        return -1;
    }
    if (timeout_ms < 0) {
        timeout_ms = 0;
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    std::uint8_t buffer[kMaxBufferBytes];

    while (pending_.empty()) {
        const auto now = std::chrono::steady_clock::now();
        int wait_ms = 0;
        if (timeout_ms > 0) {
            if (now >= deadline) {
                return 0;
            }
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            wait_ms = remaining > 0 ? static_cast<int>(remaining) : 1;
        }

        pollfd descriptor{fd_, POLLIN, 0};
        const int poll_result = ::poll(&descriptor, 1, wait_ms);
        if (poll_result < 0) {
            if (errno == EINTR) {
                continue;
            }
            last_error_ = std::string("poll failed: ") + std::strerror(errno);
            return -1;
        }
        if (poll_result == 0) {
            return 0;
        }
        if ((descriptor.revents & POLLNVAL) != 0) {
            last_error_ = "invalid serial descriptor";
            return -1;
        }
        if ((descriptor.revents & (POLLERR | POLLHUP)) != 0 &&
            (descriptor.revents & POLLIN) == 0) {
            last_error_ = "serial port error or disconnect";
            return -1;
        }
        if ((descriptor.revents & POLLIN) == 0) {
            continue;
        }

        const ssize_t bytes_read = ::read(fd_, buffer, sizeof(buffer));
        if (bytes_read < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                if (timeout_ms == 0) {
                    return 0;
                }
                continue;
            }
            last_error_ = std::string("serial read failed: ") + std::strerror(errno);
            return -1;
        }
        if (bytes_read == 0) {
            if (timeout_ms == 0) {
                return 0;
            }
            continue;
        }

        total_bytes_ += static_cast<unsigned long long>(bytes_read);
        auto frames = parser_.Feed(buffer, static_cast<std::size_t>(bytes_read));
        for (const auto& frame : frames) {
            pending_.push_back(frame);
        }
    }

    out = pending_.front();
    pending_.pop_front();
    return 1;
}

}  // namespace sbus
