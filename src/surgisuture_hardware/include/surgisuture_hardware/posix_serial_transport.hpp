#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "surgisuture_hardware/transport.hpp"

namespace surgisuture::hardware
{

/// Linux POSIX termios serial implementation of ITransport.
/// Works with real /dev/ttyUSB*, /dev/ttyACM*, udev symlinks, and virtual PTYs.
class PosixSerialTransport : public ITransport
{
public:
  PosixSerialTransport(std::string port_path, int baud_rate);
  ~PosixSerialTransport() override;

  PosixSerialTransport(const PosixSerialTransport &) = delete;
  PosixSerialTransport & operator=(const PosixSerialTransport &) = delete;

  bool open() override;
  void close() override;
  bool is_open() const override;

  std::ptrdiff_t write(const uint8_t * data, std::size_t size) override;
  std::ptrdiff_t read(uint8_t * buffer, std::size_t max_size, int timeout_ms) override;
  std::string endpoint_description() const override;

  const std::string & last_error() const { return last_error_; }

private:
  std::string port_path_;
  int baud_rate_;
  int fd_{-1};
  std::string last_error_;
};

}  // namespace surgisuture::hardware
