// Fake UART port for host-side testing of the HM-11 driver.
// Records transmitted bytes; serves scripted receive chunks in order.
#ifndef HM11_TEST_FAKE_UART_HPP
#define HM11_TEST_FAKE_UART_HPP

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "hm11/uart.hpp"

namespace hm11test {

class FakeUartPort : public hm11::IUartPort {
 public:
  struct Chunk {
    std::vector<std::uint8_t> bytes;
    hm11::UartStatus status = hm11::UartStatus::Ok;
  };

  hm11::UartDataSize data_size() const override { return hm11::UartDataSize::Data_Size_8b; }

  hm11::UartStatus transmit(std::span<const std::uint8_t> data,
                             std::uint32_t /*timeout_ms*/) override {
    transmitted.insert(transmitted.end(), data.begin(), data.end());
    return transmitStatus;
  }

  hm11::UartStatus receive(std::span<std::uint8_t> buffer,
                           std::uint32_t /*timeout_ms*/) override {
    if (rxChunks.empty()) {
      // No more scripted data: fill with zeros and report Ok, mirroring a
      // quiet line that timed out with no bytes would normally be an error,
      // but the Ada driver's caller checks content, not status, in most paths.
      std::fill(buffer.begin(), buffer.end(), 0);
      lastReceiveStatus = hm11::UartStatus::Err_Timeout;
      return hm11::UartStatus::Err_Timeout;
    }
    Chunk chunk = std::move(rxChunks.front());
    rxChunks.pop_front();
    const std::size_t n = std::min(chunk.bytes.size(), buffer.size());
    std::copy(chunk.bytes.begin(), chunk.bytes.begin() + n, buffer.begin());
    if (n < buffer.size()) {
      std::fill(buffer.begin() + n, buffer.end(), 0);
    }
    lastReceiveStatus = chunk.status;
    return chunk.status;
  }

  // Test helpers -------------------------------------------------------------
  void queueResponse(const std::string& bytes, hm11::UartStatus status = hm11::UartStatus::Ok) {
    Chunk c;
    c.bytes.assign(bytes.begin(), bytes.end());
    c.status = status;
    rxChunks.push_back(std::move(c));
  }
  void queueResponse(const std::vector<std::uint8_t>& bytes,
                     hm11::UartStatus status = hm11::UartStatus::Ok) {
    rxChunks.push_back(Chunk{bytes, status});
  }

  std::string transmittedString() const {
    return std::string(transmitted.begin(), transmitted.end());
  }

  hm11::UartStatus transmitStatus = hm11::UartStatus::Ok;
  hm11::UartStatus lastReceiveStatus = hm11::UartStatus::Ok;
  std::vector<std::uint8_t> transmitted;
  std::deque<Chunk> rxChunks;
};

}  // namespace hm11test

#endif  // HM11_TEST_FAKE_UART_HPP
