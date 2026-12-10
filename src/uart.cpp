#include "hm11/uart.hpp"

#include <cstring>

namespace hm11 {

UartStatus defaultReceiveHandler(IUartPort& port, std::uint8_t* received,
                                 std::size_t length, std::uint32_t timeout_ms,
                                 bool /*as_stream*/) {
  if (received == nullptr || length == 0) return UartStatus::Err_Error;
  std::memset(received, 0, length);
  return port.receive(std::span<std::uint8_t>(received, length), timeout_ms);
}

}  // namespace hm11
