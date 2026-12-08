#include "transport/serial.hpp"
#include <algorithm>
#include <cstring>
#include <stdexcept>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#elif defined(__linux__)
#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace motor_stream {
namespace {
#ifdef _WIN32
std::runtime_error windows_error(const char* where) {
    return std::runtime_error(std::string(where) + " (Windows error " + std::to_string(GetLastError()) + ")");
}
class Serial final : public ByteChannel {
public:
    ~Serial() override {
        if (port_ != INVALID_HANDLE_VALUE) {
            CancelIoEx(port_, nullptr);
            DWORD ignored = 0;
            if (read_pending_) GetOverlappedResult(port_, &rx_, &ignored, TRUE);
            if (write_pending_) GetOverlappedResult(port_, &tx_, &ignored, TRUE);
            CloseHandle(port_);
        }
        if (rx_.hEvent) CloseHandle(rx_.hEvent);
        if (tx_.hEvent) CloseHandle(tx_.hEvent);
    }
    void open(const std::string& port, unsigned baud) {
        const std::string prefix = R"(\\.\)";
        const std::string path = port.compare(0, prefix.size(), prefix) == 0 ? port : prefix + port;
        const int length = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path.c_str(), -1, nullptr, 0);
        if (!length) throw windows_error("invalid port name");
        std::wstring wide(size_t(length), L'\0');
        if (!MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, path.c_str(), -1, wide.data(), length))
            throw windows_error("invalid port name");
        port_ = CreateFileW(wide.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
                            FILE_FLAG_OVERLAPPED, nullptr);
        if (port_ == INVALID_HANDLE_VALUE) throw windows_error("open serial port");
        rx_.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        tx_.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        if (!rx_.hEvent || !tx_.hEvent) throw windows_error("create serial events");
        DCB dcb{};
        dcb.DCBlength = sizeof dcb;
        if (!GetCommState(port_, &dcb)) throw windows_error("read serial configuration");
        dcb.BaudRate = baud;
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fParity = dcb.fOutxCtsFlow = dcb.fOutxDsrFlow = dcb.fDsrSensitivity = FALSE;
        dcb.fOutX = dcb.fInX = dcb.fErrorChar = dcb.fNull = dcb.fAbortOnError = FALSE;
        dcb.fDtrControl = DTR_CONTROL_DISABLE;
        dcb.fRtsControl = RTS_CONTROL_DISABLE;
        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        if (!SetCommState(port_, &dcb) || !SetCommTimeouts(port_, &timeouts) ||
            !PurgeComm(port_, PURGE_RXCLEAR | PURGE_TXCLEAR)) throw windows_error("configure serial port");
    }
    ptrdiff_t read(uint8_t* data, size_t size) override {
        if (check_write() < 0) return -1;
        if (rx_offset_ == rx_count_) {
            DWORD count = 0;
            if (read_pending_) {
                if (!GetOverlappedResult(port_, &rx_, &count, FALSE)) {
                    if (GetLastError() == ERROR_IO_INCOMPLETE) return 0;
                    read_pending_ = false;
                    return -1;
                }
                read_pending_ = false;
            } else {
                ResetEvent(rx_.hEvent);
                if (!ReadFile(port_, read_buffer_, sizeof read_buffer_, &count, &rx_)) {
                    if (GetLastError() != ERROR_IO_PENDING) return -1;
                    read_pending_ = true;
                    return 0;
                }
            }
            rx_count_ = count;
            rx_offset_ = 0;
        }
        const size_t count = std::min(size, rx_count_ - rx_offset_);
        std::memcpy(data, read_buffer_ + rx_offset_, count);
        rx_offset_ += count;
        return ptrdiff_t(count);
    }
    ptrdiff_t write(const uint8_t* data, size_t size) override {
        const int ready = check_write();
        if (ready <= 0) return ready;
        const DWORD count = DWORD(std::min(size, sizeof write_buffer_));
        std::memcpy(write_buffer_, data, count);
        ResetEvent(tx_.hEvent);
        DWORD transferred = 0;
        if (WriteFile(port_, write_buffer_, count, &transferred, &tx_)) return transferred;
        if (GetLastError() != ERROR_IO_PENDING) return -1;
        write_pending_ = true;
        requested_ = count;
        return count;
    }
private:
    int check_write() {
        if (broken_) return -1;
        if (!write_pending_) return 1;
        DWORD count = 0;
        if (!GetOverlappedResult(port_, &tx_, &count, FALSE)) {
            if (GetLastError() == ERROR_IO_INCOMPLETE) return 0;
            broken_ = true;
        } else if (count != requested_) broken_ = true;
        write_pending_ = false;
        return broken_ ? -1 : 1;
    }
    HANDLE port_ = INVALID_HANDLE_VALUE;
    OVERLAPPED rx_{}, tx_{};
    bool read_pending_ = false, write_pending_ = false, broken_ = false;
    uint8_t read_buffer_[128]{}, write_buffer_[frame_size]{};
    DWORD requested_ = 0;
    size_t rx_count_ = 0, rx_offset_ = 0;
};
#elif defined(__linux__)
speed_t speed(unsigned baud) {
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::runtime_error("unsupported termios baud");
    }
}
std::runtime_error posix_error(const char* where) {
    return std::runtime_error(std::string(where) + ": " + std::strerror(errno);
}
class Serial final : public ByteChannel {
public:
    ~Serial() override { if (fd_ >= 0) ::close(fd_); }
    void open(const std::string& port, unsigned baud) {
        const auto rate = speed(baud);
        fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) throw posix_error("open serial port");
        termios t{};
        if (tcgetattr(fd_, &t) < 0) throw posix_error("get serial configuration");
        cfmakeraw(&t);
        t.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
        t.c_cflag |= CS8 | CLOCAL | CREAD;
        t.c_cc[VMIN] = 1;
        t.c_cc[VTIME] = 0;
        if (cfsetispeed(&t, rate) < 0 || cfsetospeed(&t, rate) < 0 ||
            tcsetattr(fd_, TCSANOW, &t) < 0 || tcflush(fd_, TCIOFLUSH) < 0)
            throw posix_error("configure serial port");
    }
    ptrdiff_t read(uint8_t* data, size_t size) override {
        const auto count = ::read(fd_, data, size);
        return count == 0 ? -1 : normalize(count);
    }
    ptrdiff_t write(const uint8_t* data, size_t size) override { return normalize(::write(fd_, data, size)); }
private:
    static ptrdiff_t normalize(ptrdiff_t count) {
        if (count >= 0) return count;
        return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR ? 0 : -1;
    }
    int fd_ = -1;
};
#endif
}
std::unique_ptr<ByteChannel> open_serial(const std::string& port, unsigned baud) {
#if defined(_WIN32) || defined(__linux__)
    auto channel = std::make_unique<Serial>();
    channel->open(port, baud);
    return channel;
#else
    (void)port;
    (void)baud;
    throw std::runtime_error("serial transport requires Windows or Linux");
#endif
}
}
