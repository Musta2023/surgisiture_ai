#include "surgisuture_hardware/posix_serial_transport.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace surgisuture::hardware
{

namespace
{
speed_t to_termios_baud(int baud_rate)
{
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B0;
  }
}
}  // namespace

PosixSerialTransport::PosixSerialTransport(std::string port_path, int baud_rate)
: port_path_(std::move(port_path)), baud_rate_(baud_rate)
{
}

PosixSerialTransport::~PosixSerialTransport()
{
  close();
}

bool PosixSerialTransport::open()
{
  close();
  last_error_.clear();

  const speed_t speed = to_termios_baud(baud_rate_);
  if (speed == B0) {
    last_error_ = "Unsupported baud rate: " + std::to_string(baud_rate_);
    return false;
  }

  fd_ = ::open(port_path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    last_error_ = "open(" + port_path_ + ") failed: " + std::strerror(errno);
    return false;
  }

  struct termios tty;
  std::memset(&tty, 0, sizeof(tty));
  if (::tcgetattr(fd_, &tty) != 0) {
    last_error_ = std::string("tcgetattr failed: ") + std::strerror(errno);
    close();
    return false;
  }

  ::cfmakeraw(&tty);
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    last_error_ = std::string("tcsetattr failed: ") + std::strerror(errno);
    close();
    return false;
  }

  ::tcflush(fd_, TCIOFLUSH);
  return true;
}

void PosixSerialTransport::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool PosixSerialTransport::is_open() const
{
  return fd_ >= 0;
}

std::ptrdiff_t PosixSerialTransport::write(const uint8_t * data, std::size_t size)
{
  if (fd_ < 0 || data == nullptr) {
    return -1;
  }
  std::size_t total = 0;
  while (total < size) {
    const ssize_t n = ::write(fd_, data + total, size - total);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        struct pollfd pfd {fd_, POLLOUT, 0};
        if (::poll(&pfd, 1, 50) <= 0) {
          last_error_ = "serial write timeout";
          return -1;
        }
        continue;
      }
      last_error_ = std::string("write failed: ") + std::strerror(errno);
      return -1;
    }
    total += static_cast<std::size_t>(n);
  }
  return static_cast<std::ptrdiff_t>(total);
}

std::ptrdiff_t PosixSerialTransport::read(uint8_t * buffer, std::size_t max_size, int timeout_ms)
{
  if (fd_ < 0 || buffer == nullptr || max_size == 0) {
    return -1;
  }

  struct pollfd pfd {fd_, POLLIN, 0};
  const int pret = ::poll(&pfd, 1, timeout_ms);
  if (pret < 0) {
    if (errno == EINTR) {
      return 0;
    }
    last_error_ = std::string("poll failed: ") + std::strerror(errno);
    return -1;
  }
  if (pret == 0) {
    return 0;
  }
  if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
    last_error_ = "serial port disconnected (POLLHUP/POLLERR)";
    return -1;
  }

  const ssize_t n = ::read(fd_, buffer, max_size);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    last_error_ = std::string("read failed: ") + std::strerror(errno);
    return -1;
  }
  return static_cast<std::ptrdiff_t>(n);
}

std::string PosixSerialTransport::endpoint_description() const
{
  return "serial://" + port_path_ + "@" + std::to_string(baud_rate_);
}

}  // namespace surgisuture::hardware
