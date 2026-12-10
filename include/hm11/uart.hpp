// HM-11/CC2541 BLE UART driver — HAL abstraction (injected hardware interface).
#ifndef HM11_UART_HPP
#define HM11_UART_HPP

#include <cstdint>
#include <functional>
#include <span>

#include "hm11/types.hpp"

namespace hm11 {

class IUartPort {
 public:
  virtual ~IUartPort() = default;
  virtual UartDataSize data_size() const = 0;
  virtual UartStatus transmit(std::span<const std::uint8_t> data,
                              std::uint32_t timeout_ms) = 0;
  virtual UartStatus receive(std::span<std::uint8_t> buffer,
                             std::uint32_t timeout_ms) = 0;
};

// Callback signatures matching the Ada Receive_Handler / Last_Read_Position_Handler.
// `Received` points to the destination buffer; `Length` is its capacity in bytes.
using ReceiveHandler = std::function<UartStatus(
    IUartPort& port, std::uint8_t* received, std::size_t length,
    std::uint32_t timeout_ms, bool as_stream)>;

using LastReadPositionHandler =
    std::function<void(bool& closed, std::size_t& zero)>;

// Default receive handler: synchronous read from the port. Mirrors the Ada
// Default_Receive_Handler (not usable for streams).
UartStatus defaultReceiveHandler(IUartPort& port, std::uint8_t* received,
                                 std::size_t length, std::uint32_t timeout_ms,
                                 bool as_stream);

}  // namespace hm11

#endif  // HM11_UART_HPP
