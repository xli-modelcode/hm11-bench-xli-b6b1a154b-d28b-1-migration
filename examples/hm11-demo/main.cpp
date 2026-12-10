// hm11-demo - host-side smoke test for the HM-11 driver.
//
// Drives Hm11Driver against a scripted fake UART: transmits a sequence of AT
// commands, feeds canned module responses, and prints both the bytes the
// driver put on the wire and the parsed results. No hardware, no network.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <vector>

#include "hm11/driver.hpp"
#include "hm11/uart.hpp"

namespace {

class ScriptedUart : public hm11::IUartPort {
 public:
  hm11::UartDataSize data_size() const override { return hm11::UartDataSize::Data_Size_8b; }

  hm11::UartStatus transmit(std::span<const std::uint8_t> data,
                            std::uint32_t /*timeout_ms*/) override {
    transmitted_.insert(transmitted_.end(), data.begin(), data.end());
    return hm11::UartStatus::Ok;
  }

  hm11::UartStatus receive(std::span<std::uint8_t> buffer,
                           std::uint32_t /*timeout_ms*/) override {
    if (responses_.empty()) {
      std::fill(buffer.begin(), buffer.end(), 0);
      return hm11::UartStatus::Err_Timeout;
    }
    const std::string response = responses_.front();
    responses_.erase(responses_.begin());
    const std::size_t n = response.size() < buffer.size() ? response.size() : buffer.size();
    std::memcpy(buffer.data(), response.data(), n);
    std::fill(buffer.begin() + static_cast<std::ptrdiff_t>(n), buffer.end(), 0);
    return hm11::UartStatus::Ok;
  }

  void expect(std::string response) { responses_.push_back(std::move(response)); }
  std::string transmittedString() const {
    return std::string(transmitted_.begin(), transmitted_.end());
  }

 private:
  std::vector<std::uint8_t> transmitted_;
  std::vector<std::string> responses_;
};

const char* statusName(hm11::UartStatus status) {
  switch (status) {
    case hm11::UartStatus::Ok: return "Ok";
    case hm11::UartStatus::Err_Error: return "Err_Error";
    case hm11::UartStatus::Err_Timeout: return "Err_Timeout";
    case hm11::UartStatus::Busy: return "Busy";
  }
  return "?";
}

void printHex(const char* data, std::size_t n) {
  for (std::size_t i = 0; i < n; ++i) {
    const unsigned char c = static_cast<unsigned char>(data[i]);
    if (c >= 32 && c < 127) std::putchar(static_cast<char>(c));
    else if (c == '\r') std::printf("\\r");
    else if (c == '\n') std::printf("\\n");
    else std::printf("\\x%02X", c);
  }
}

}  // namespace

int main() {
  ScriptedUart port;
  // Canned module responses, in the order the driver will read them.
  port.expect("OK+Get:1");              // getRole      -> Central
  port.expect("OK+Set:0");              // setRole(Peripheral)
  port.expect("OK");                    // test
  port.expect("OK+ADDR:B4994C123456");  // getMacAddress

  hm11::Hm11Driver driver(port, hm11::defaultReceiveHandler, {});

  std::printf("== hm11-demo (scripted fake UART) ==\n\n");

  hm11::UartStatus status = hm11::UartStatus::Ok;

  hm11::Role role = hm11::Role::Peripheral;
  driver.getRole(role, status);
  std::printf("getRole             -> %s role=%s\n", statusName(status),
              role == hm11::Role::Central ? "Central" : "Peripheral");

  driver.setRole(hm11::Role::Peripheral, status);
  std::printf("setRole(Peripheral) -> %s\n", statusName(status));

  driver.test(status);
  std::printf("test (AT)           -> %s\n", statusName(status));

  hm11::MACAddress mac{};
  driver.getMacAddress(mac, status);
  std::printf("getMacAddress       -> %s  mac=%.*s\n", statusName(status),
              static_cast<int>(mac.size()), mac.data());

  const std::string wire = port.transmittedString();
  std::printf("\nbytes on the wire: ");
  printHex(wire.data(), wire.size());
  std::printf("\n");
  return 0;
}
