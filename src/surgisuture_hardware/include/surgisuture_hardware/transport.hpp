#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace surgisuture::hardware
{

/// Transport-agnostic byte stream interface.
/// Allows swapping USB Serial (Milestone 4) for CAN, Ethernet, or MockTransport
/// without modifying the robot control layer.
class ITransport
{
public:
  virtual ~ITransport() = default;

  virtual bool open() = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;

  virtual std::ptrdiff_t write(const uint8_t * data, std::size_t size) = 0;
  virtual std::ptrdiff_t read(uint8_t * buffer, std::size_t max_size, int timeout_ms) = 0;
  virtual std::string endpoint_description() const = 0;
};

/// In-memory deterministic transport for unit and hardware-in-the-loop testing.
class MockTransport : public ITransport
{
public:
  bool open() override
  {
    open_ = true;
    return true;
  }

  void close() override
  {
    open_ = false;
  }

  bool is_open() const override
  {
    return open_;
  }

  std::ptrdiff_t write(const uint8_t * data, std::size_t size) override
  {
    if (!open_ || data == nullptr) {
      return -1;
    }
    tx_history_.insert(tx_history_.end(), data, data + size);
    return static_cast<std::ptrdiff_t>(size);
  }

  std::ptrdiff_t read(uint8_t * buffer, std::size_t max_size, int /*timeout_ms*/) override
  {
    if (!open_ || buffer == nullptr) {
      return -1;
    }
    std::size_t count = 0;
    while (count < max_size && !rx_queue_.empty()) {
      buffer[count++] = rx_queue_.front();
      rx_queue_.pop_front();
    }
    return static_cast<std::ptrdiff_t>(count);
  }

  std::string endpoint_description() const override
  {
    return "mock://in-memory";
  }

  void inject_rx(const std::vector<uint8_t> & bytes)
  {
    for (uint8_t b : bytes) {
      rx_queue_.push_back(b);
    }
  }

  const std::vector<uint8_t> & tx_history() const
  {
    return tx_history_;
  }

private:
  bool open_{false};
  std::deque<uint8_t> rx_queue_;
  std::vector<uint8_t> tx_history_;
};

}  // namespace surgisuture::hardware
