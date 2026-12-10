#include "hm11/driver.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

namespace hm11 {

bool parseUnsigned(const std::uint8_t* data, std::size_t len, unsigned long& out) {
  if (data == nullptr || len == 0) return false;
  unsigned long value = 0;
  for (std::size_t i = 0; i < len; ++i) {
    const std::uint8_t c = data[i];
    if (c < '0' || c > '9') return false;
    value = value * 10UL + static_cast<unsigned long>(c - '0');
  }
  out = value;
  return true;
}

Hm11Driver::Hm11Driver(IUartPort& port, ReceiveHandler receive,
                       LastReadPositionHandler lastReadPosition)
    : port_(port),
      receive_(std::move(receive)),
      lastReadPosition_(std::move(lastReadPosition)) {}

UartStatus Hm11Driver::transmit(std::string_view command) {
  return port_.transmit(std::span<const std::uint8_t>(
                            reinterpret_cast<const std::uint8_t*>(command.data()),
                            command.size()),
                        kDefaultTimeoutMs);
}

UartStatus Hm11Driver::transmit(std::string_view command,
                                std::span<const std::uint8_t> data) {
  std::string combined;
  combined.reserve(command.size() + data.size());
  combined.append(command);
  combined.append(reinterpret_cast<const char*>(data.data()), data.size());
  return transmit(combined);
}

void Hm11Driver::checkResponse(const std::uint8_t* received, std::size_t length,
                               std::string_view expect, UartStatus& status) {
  if (status != UartStatus::Ok) return;
  if (length < expect.size()) {
    status = UartStatus::Err_Error;
    return;
  }
  if (std::memcmp(received, expect.data(), expect.size()) != 0) {
    status = UartStatus::Err_Error;
  }
}

UartStatus Hm11Driver::receiveInto(std::uint8_t* data, std::size_t length,
                                   std::uint32_t timeoutMs, bool asStream,
                                   UartStatus& status) {
  std::memset(data, 0, length);
  if (!receive_) {
    status = UartStatus::Err_Error;
    return status;
  }
  status = receive_(port_, data, length, timeoutMs, asStream);
  return status;
}

UartStatus Hm11Driver::transmitAndCheck(std::string_view command,
                                        std::string_view expect,
                                        std::size_t length, UartStatus& status) {
  status = transmit(command);
  if (status != UartStatus::Ok) return status;

  receiveInto(buffer_.data(), length, kDefaultTimeoutMs, /*asStream=*/false, status);
  if (status != UartStatus::Ok) return status;

  checkResponse(buffer_.data(), length, expect, status);
  return status;
}

UartStatus Hm11Driver::transmitAndCheck(std::string_view command,
                                        std::string_view expect,
                                        UartStatus& status) {
  return transmitAndCheck(command, expect, expect.size(), status);
}

bool Hm11Driver::readBoolAt(std::size_t offset) const {
  return buffer_.at(offset) == static_cast<std::uint8_t>('1');
}

// Ada decodes two switches (white list, battery monitor) as "anything but '0' is true".
bool Hm11Driver::readBoolNonZeroAt(std::size_t offset) const {
  return buffer_.at(offset) != static_cast<std::uint8_t>('0');
}

std::string Hm11Driver::bufferString(std::size_t offset, std::size_t length) const {
  return std::string(reinterpret_cast<const char*>(buffer_.data() + offset), length);
}

// --- Test / utility commands -------------------------------------------------

void Hm11Driver::test(UartStatus& status) {
  transmitAndCheck("AT", "OK", status);
}

std::string Hm11Driver::softwareVersion(UartStatus& status) {
  status = transmit("AT+VERS?");
  if (status != UartStatus::Ok) return "";
  receiveInto(buffer_.data(), buffer_.size(), kDefaultTimeoutMs, /*asStream=*/false,
              status);
  if (status != UartStatus::Ok) return "";
  const std::size_t zero = buffer_.find_zero(0);
  if (zero >= buffer_.size()) return "";
  return bufferString(0, zero);
}

void Hm11Driver::disconnect(UartStatus& status) {
  transmitAndCheck("AT", WhenDisconnectedMessage, status);
}

void Hm11Driver::sleep(UartStatus& status) {
  transmitAndCheck("AT+SLEEP", "OK+SLEEP", status);
}

void Hm11Driver::wakeUp(UartStatus& status) {
  // The Ada driver sends 7 'W' characters.
  transmitAndCheck("WWWWWWW", "OK+WAKE", status);
}

void Hm11Driver::reset(UartStatus& status) {
  transmitAndCheck("AT+RENEW", "OK+RENEW", status);
}

void Hm11Driver::restart(UartStatus& status) {
  transmitAndCheck("AT+RESET", "OK+RESET", status);
}

void Hm11Driver::startWorking(UartStatus& status) {
  transmitAndCheck("AT+START", "OK+START", status);
}

void Hm11Driver::clearLastConnectedAddress(UartStatus& status) {
  transmitAndCheck("AT+CLEAR", "OK+CLEAR", status);
}

void Hm11Driver::removeBondInformation(UartStatus& status) {
  transmitAndCheck("AT+ERASE", "OK+ERASE", status);
}

// --- Connection ----------------------------------------------------------------

void Hm11Driver::connectLastDevice(ConnectResult& result, UartStatus& status) {
  result = ConnectResult::Other_Error;
  std::string expect = WhenConnectedMessage;
  transmitAndCheck("AT+CONNL", expect, expect.size() + 1, status);
  if (status == UartStatus::Ok) {
    result = connectResultFromWire(static_cast<char>(buffer_.at(expect.size())));
  }
}

void Hm11Driver::connect(MACAddressType macType, const MACAddress& address,
                         ConnectResult& result, UartStatus& status) {
  result = ConnectResult::Other_Error;
  const std::string t(1, toWire(macType));
  const std::string a = view(address);
  const std::string expect = std::string("OK+CO") + t + t;
  transmitAndCheck(std::string("AT+CO") + t + a, expect, expect.size() + 1, status);
  if (status == UartStatus::Ok) {
    result = connectResultFromWire(static_cast<char>(buffer_.at(expect.size())));
  }
}

void Hm11Driver::connect(DiscoveredIndex index, ConnectResult& result,
                         UartStatus& status) {
  result = ConnectResult::Other_Error;
  const std::string expect = WhenConnectedMessage;
  transmitAndCheck("AT+CONN" + std::to_string(index), expect, expect.size() + 1,
                   status);
  if (status == UartStatus::Ok) {
    result = connectResultFromWire(static_cast<char>(buffer_.at(expect.size())));
  }
}

// --- Role / device info ---------------------------------------------------------

void Hm11Driver::setRole(Role value, UartStatus& status) {
  const char c = toWire(value);
  const std::string payload(1, c);
  transmitAndCheck(std::string("AT+ROLE") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getRole(Role& result, UartStatus& status) {
  transmitAndCheck("AT+ROLE?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) {
    Role parsed{};
    if (fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
      result = parsed;
    } else {
      status = UartStatus::Err_Error;
    }
  }
}

void Hm11Driver::getMacAddress(MACAddress& result, UartStatus& status) {
  const std::string expect = "OK+ADDR:";
  transmitAndCheck("AT+ADDR?", expect, expect.size() + result.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + expect.size(), result.size());
  }
}

void Hm11Driver::getLastConnectedDeviceAddress(MACAddress& result, UartStatus& status) {
  const std::string expect = "OK+RADD:";
  transmitAndCheck("AT+RADD?", expect, expect.size() + result.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + expect.size(), result.size());
  }
}

// --- Small typed helpers for the many "1-char enum" commands ------------------
// --- Advertising ------------------------------------------------------------

void Hm11Driver::setAdvertisingInterval(AdvertisingInterval value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+ADVI") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getAdvertisingInterval(AdvertisingInterval& result, UartStatus& status) {
  transmitAndCheck("AT+ADVI?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  AdvertisingInterval parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setAdvertisingType(AdvertisingType value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+ADTY") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getAdvertisingType(AdvertisingType& result, UartStatus& status) {
  transmitAndCheck("AT+ADTY?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  AdvertisingType parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setReliableAdvertisingMode(AdvertisingMode mode, UartStatus& status) {
  const char c = toWire(mode);
  transmitAndCheck(std::string("AT+RELI") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getReliableAdvertisingMode(AdvertisingMode& mode, UartStatus& status) {
  transmitAndCheck("AT+RELI?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  AdvertisingMode parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  mode = parsed;
}

void Hm11Driver::setAdvertisingFlag(const AdvertisingFlag& flag, UartStatus& status) {
  const std::string s = view(flag);
  transmitAndCheck("AT+FLAG" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::setModuleAdvertisementData(const AdvertisementData& data,
                                            UartStatus& status) {
  const std::string s = view(data);
  transmitAndCheck("AT+PACK" + s, std::string(OkSet) + s, status);
}

// --- White list --------------------------------------------------------------

void Hm11Driver::setWhiteListSwitch(bool value, UartStatus& status) {
  const char c = boolToWire(value);
  transmitAndCheck(std::string("AT+ALLO") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getWhiteListSwitch(bool& result, UartStatus& status) {
  transmitAndCheck("AT+ALLO?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) result = readBoolNonZeroAt(std::string_view(OkGet).size());
}

void Hm11Driver::setWhiteListMacAddresses(std::uint8_t index, const MACAddress& value,
                                          UartStatus& status) {
  const std::string i = std::to_string(index);
  const std::string m = view(value);
  transmitAndCheck("AT+AD" + i + m, std::string(OkSet) + m, status);
}

void Hm11Driver::getWhiteListMacAddress(std::uint8_t index, MACAddress& result,
                                        UartStatus& status) {
  const std::string i = std::to_string(index);
  const std::string expect = "OK+AD" + i + "?:";
  transmitAndCheck("AT+AD" + i + "??", expect, expect.size() + result.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + expect.size(), result.size());
  }
}

// --- Battery -------------------------------------------------------------------

void Hm11Driver::setBatteryMonitorSwitch(bool value, UartStatus& status) {
  const char c = boolToWire(value);
  transmitAndCheck(std::string("AT+BATC") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getBatteryMonitorSwitch(bool& result, UartStatus& status) {
  transmitAndCheck("AT+BATC?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) result = readBoolNonZeroAt(std::string_view(OkGet).size());
}

void Hm11Driver::setBatteryInformation(unsigned percent, UartStatus& status) {
  const std::string i = std::to_string(percent);
  const std::string expect = "OK+BATT";
  transmitAndCheck("AT+BATT" + i, expect, expect.size() + 3, status);
}

void Hm11Driver::queryBatteryInformation(unsigned& result, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+BATT?", OkGet, off + 3, status);
  if (status != UartStatus::Ok) return;
  const std::size_t zero = buffer_.find_zero(off);
  const std::size_t end = (zero == ResponseBuffer::kCapacity || zero > off + 3) ? off + 3 : zero;
  unsigned long parsed = 0;
  if (!parseUnsigned(buffer_.data() + off, end - off, parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = static_cast<unsigned>(parsed);
}

// --- UART ---------------------------------------------------------------------

void Hm11Driver::setUartBaudRate(UARTBaudRate value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+BAUD") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getUartBaudRate(UARTBaudRate& result, UartStatus& status) {
  transmitAndCheck("AT+BAUD?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  UARTBaudRate parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setUartFlowControlSwitch(bool value, UartStatus& status) {
  const char c = boolToWire(value);
  transmitAndCheck(std::string("AT+FIOW") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getUartFlowControlSwitch(bool& result, UartStatus& status) {
  transmitAndCheck("AT+FIOW?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) result = readBoolAt(std::string_view(OkGet).size());
}

void Hm11Driver::setUartSleepType(UARTSleepType value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+UART") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getUartSleepType(UARTSleepType& result, UartStatus& status) {
  transmitAndCheck("AT+UART?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  UARTSleepType parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setStopBit(StopBit value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+STOP") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getStopBit(StopBit& result, UartStatus& status) {
  transmitAndCheck("AT+STOP?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  StopBit parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setParityBit(ParityBit value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+PARI") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getParityBit(ParityBit& result, UartStatus& status) {
  transmitAndCheck("AT+PARI?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  ParityBit parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

// --- Link layer -----------------------------------------------------------------

void Hm11Driver::setMinimumLinkLayerConnectionInterval(LinkLayerConnectionInterval value,
                                                        UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+COMI") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getMinimumLinkLayerConnectionInterval(
    LinkLayerConnectionInterval& result, UartStatus& status) {
  transmitAndCheck("AT+COMI?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  LinkLayerConnectionInterval parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setMaximumLinkLayerConnectionInterval(LinkLayerConnectionInterval value,
                                                        UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+COMA") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getMaximumLinkLayerConnectionInterval(
    LinkLayerConnectionInterval& result, UartStatus& status) {
  transmitAndCheck("AT+COMA?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  LinkLayerConnectionInterval parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setLinkLayerConnectionSlaveLatency(LayerConnectionLatency value,
                                                    UartStatus& status) {
  const std::string s = std::to_string(static_cast<unsigned>(value));
  transmitAndCheck("AT+COLA" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::getLinkLayerConnectionSlaveLatency(LayerConnectionLatency& result,
                                                    UartStatus& status) {
  transmitAndCheck("AT+COLA?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  unsigned long v = 0;
  if (!parseUnsigned(buffer_.data() + std::string_view(OkGet).size(), 1, v) || v > 4) {
    status = UartStatus::Err_Error;
    return;
  }
  result = static_cast<LayerConnectionLatency>(v);
}

void Hm11Driver::setConnectionSupervisionTimeout(ConnectionSupervisionTimeout value,
                                                UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+COSU") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getConnectionSupervisionTimeout(ConnectionSupervisionTimeout& result,
                                                 UartStatus& status) {
  transmitAndCheck("AT+COSU?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  ConnectionSupervisionTimeout parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::setUpdateConnection(bool value, UartStatus& status) {
  const char c = boolToWire(value);
  transmitAndCheck(std::string("AT+COUP") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getUpdateConnection(bool& result, UartStatus& status) {
  transmitAndCheck("AT+COUP?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) result = readBoolAt(std::string_view(OkGet).size());
}

// --- iBeacon -----------------------------------------------------------------

void Hm11Driver::setIBeaconDeployMode(iBeaconDeployMode value, UartStatus& status) {
  const std::string v = std::to_string(static_cast<unsigned>(value) + 1);
  transmitAndCheck("AT+DELO" + v, std::string("OK+DELO") + v, status);
}

void Hm11Driver::setIBeaconSwitch(bool value, UartStatus& status) {
  const char c = boolToWire(value);
  transmitAndCheck(std::string("AT+IBEA") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getIBeaconSwitch(bool& result, UartStatus& status) {
  transmitAndCheck("AT+IBEA?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) result = readBoolAt(std::string_view(OkGet).size());
}

void Hm11Driver::setIBeaconUUID(const iBeaconUUID& value, UartStatus& status) {
  const std::string s = view(value);
  for (unsigned i = 0; i < 4; ++i) {
    const std::string idx = std::to_string(i);
    const std::string chunk = s.substr(i * 8, 8);
    transmitAndCheck("AT+IBE" + idx + "0x" + chunk,
                     std::string(OkSet) + idx + "0x" + chunk, status);
    if (status != UartStatus::Ok) return;
  }
}

void Hm11Driver::getIBeaconUUID(iBeaconUUID& result, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  for (unsigned i = 0; i < 4; ++i) {
    const std::string idx = std::to_string(i);
    transmitAndCheck("AT+IBE" + idx + "?", OkGet, off + 10, status);
    if (status != UartStatus::Ok) return;
    // Ada reads 8 bytes starting after "OK+Get:" + "0x" prefix.
    std::memcpy(result.data() + i * 8, buffer_.data() + off + 2, 8);
  }
}

void Hm11Driver::setIBeaconMajorVersion(const VersionType& version, UartStatus& status) {
  const std::string s = view(version);
  transmitAndCheck("AT+MARJ0x" + s, std::string(OkSet) + "0x" + s, status);
}

void Hm11Driver::getIBeaconMajorVersion(VersionType& version, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+MARJ?", OkGet, off + version.size() + 2, status);
  if (status == UartStatus::Ok) {
    std::memcpy(version.data(), buffer_.data() + off + 2, version.size());
  }
}

void Hm11Driver::setIBeaconMinorVersion(const VersionType& version, UartStatus& status) {
  const std::string s = view(version);
  transmitAndCheck("AT+MINO0x" + s, std::string(OkSet) + "0x" + s, status);
}

void Hm11Driver::getIBeaconMinorVersion(VersionType& version, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+MINO?", OkGet, off + version.size() + 2, status);
  if (status == UartStatus::Ok) {
    std::memcpy(version.data(), buffer_.data() + off + 2, version.size());
  }
}

void Hm11Driver::setIBeaconMeasuredPower(const MeasuredPower& power, UartStatus& status) {
  const std::string s = view(power);
  transmitAndCheck("AT+MEAS0x" + s, std::string(OkSet) + "0x" + s, status);
}

void Hm11Driver::getIBeaconMeasuredPower(MeasuredPower& power, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+MEAS?", OkGet, off + power.size() + 2, status);
  if (status == UartStatus::Ok) {
    std::memcpy(power.data(), buffer_.data() + off + 2, power.size());
  }
}

// --- Module behaviour ---------------------------------------------------------

void Hm11Driver::setWorkType(WorkType work, UartStatus& status) {
  const char c = toWire(work);
  transmitAndCheck(std::string("AT+IMME") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getWorkType(WorkType& work, UartStatus& status) {
  transmitAndCheck("AT+IMME?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  WorkType parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  work = parsed;
}

void Hm11Driver::setWorkMode(WorkMode mode, UartStatus& status) {
  const char c = toWire(mode);
  transmitAndCheck(std::string("AT+MODE") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getWorkMode(WorkMode& mode, UartStatus& status) {
  transmitAndCheck("AT+MODE?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  WorkMode parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  mode = parsed;
}

void Hm11Driver::setNotifyInformation(bool notify, UartStatus& status) {
  const char c = boolToWire(notify);
  transmitAndCheck(std::string("AT+NOTI") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getNotifyInformation(bool& notify, UartStatus& status) {
  transmitAndCheck("AT+NOTI?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) notify = readBoolAt(std::string_view(OkGet).size());
}

void Hm11Driver::setNotifyMode(NotifyMode mode, UartStatus& status) {
  const char c = toWire(mode);
  transmitAndCheck(std::string("AT+NOTP") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getNotifyMode(NotifyMode& mode, UartStatus& status) {
  transmitAndCheck("AT+NOTP?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  NotifyMode parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  mode = parsed;
}

void Hm11Driver::setModuleName(std::string_view name, UartStatus& status) {
  transmitAndCheck("AT+NAME" + std::string(name), std::string(OkSet) + std::string(name),
                   status);
}

std::string Hm11Driver::getModuleName(UartStatus& status) {
  const std::string expect = "OK+NAME:";
  transmitAndCheck("AT+NAME?", expect, expect.size() + 12, status);
  if (status != UartStatus::Ok) return "";
  const std::size_t off = expect.size();
  const std::size_t zero = buffer_.find_zero(off);
  const std::size_t end = std::min(zero, off + 12);
  return bufferString(off, end - off);
}

void Hm11Driver::setOutputPower(OutputPower power, UartStatus& status) {
  const char c = toWire(power);
  transmitAndCheck(std::string("AT+PCTL") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getOutputPower(OutputPower& power, UartStatus& status) {
  transmitAndCheck("AT+PCTL?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  OutputPower parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  power = parsed;
}

void Hm11Driver::setModulePower(ModulePower power, UartStatus& status) {
  const char c = toWire(power);
  transmitAndCheck(std::string("AT+POWE") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getModulePower(ModulePower& power, UartStatus& status) {
  transmitAndCheck("AT+POWE?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  ModulePower parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  power = parsed;
}

void Hm11Driver::setModuleAutoSleep(bool sleep, UartStatus& status) {
  const char c = boolToWire(!sleep);  // Ada inverts the value.
  transmitAndCheck(std::string("AT+PWRM") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getModuleAutoSleep(bool& sleep, UartStatus& status) {
  transmitAndCheck("AT+PWRM?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) {
    sleep = buffer_.at(std::string_view(OkGet).size()) == static_cast<std::uint8_t>('0');
  }
}

void Hm11Driver::setModuleRxGain(RXGain gain, UartStatus& status) {
  const char c = toWire(gain);
  transmitAndCheck(std::string("AT+GAIN") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getModuleRxGain(RXGain& gain, UartStatus& status) {
  transmitAndCheck("AT+GAIN?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  RXGain parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  gain = parsed;
}

void Hm11Driver::setHumiInformationByteInAdvertising(const HumiInformation& info,
                                                     UartStatus& status) {
  const std::string s = view(info);
  transmitAndCheck("AT+HUMI" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::setTemperatureInformationByteInAdvertising(
    const AdvertisingTemperatureType& temperature, UartStatus& status) {
  const std::string s = view(temperature);
  transmitAndCheck("AT+TEMP0x" + s, std::string(OkSet) + "0x" + s, status);
}

// --- Sensor / pins ---------------------------------------------------------

void Hm11Driver::setSensorWorkInterval(const WorkInterval& interval,
                                       UartStatus& status) {
  const std::string s = view(interval);
  if (interval[0] == '0') {
    const std::string single(1, interval[1]);
    transmitAndCheck("AT+RAT" + single, std::string(OkSet) + single, status);
    return;
  }
  transmitAndCheck("AT+RAT" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::getSensorWorkInterval(WorkInterval& interval, UartStatus& status) {
  interval = {'0', '0'};
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+RAT??", OkGet, off + 2, status);
  if (status != UartStatus::Ok) return;
  if (buffer_.at(off + 1) == 0) {
    interval[1] = static_cast<char>(buffer_.at(off));
  } else {
    std::memcpy(interval.data(), buffer_.data() + off, 2);
  }
}

void Hm11Driver::setSensorType(SensorType value, UartStatus& status) {
  const char c = toWire(value);
  transmitAndCheck(std::string("AT+SENS") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getSensorType(SensorType& result, UartStatus& status) {
  transmitAndCheck("AT+SENS?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  SensorType parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  result = parsed;
}

void Hm11Driver::getSensorTemperatureAndHumidity(unsigned& temperature,
                                                 unsigned& humidity,
                                                 UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+TEHU?", OkGet, off + 6, status);
  if (status != UartStatus::Ok) return;
  unsigned long t = 0, h = 0;
  if (!parseUnsigned(buffer_.data() + off, 3, t) ||
      !parseUnsigned(buffer_.data() + off + 3, 3, h)) {
    status = UartStatus::Err_Error;
    return;
  }
  temperature = static_cast<unsigned>(t);
  humidity = static_cast<unsigned>(h);
}

void Hm11Driver::getModuleTemperature(InternalTemperatureType& temperature,
                                      UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+TEMP?", OkGet, off + temperature.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(temperature.data(), buffer_.data() + off, temperature.size());
  }
}

void Hm11Driver::setShowDeviceInformationWhenDiscovery(ShowDeviceInformation show,
                                                       UartStatus& status) {
  const char c = toWire(show);
  transmitAndCheck(std::string("AT+SHOW") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getShowDeviceInformationWhenDiscovery(ShowDeviceInformation& show,
                                                       UartStatus& status) {
  transmitAndCheck("AT+SHOW?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  ShowDeviceInformation parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  show = parsed;
}

void Hm11Driver::setDiscoveryTime(std::uint8_t time, UartStatus& status) {
  const std::string s = std::to_string(static_cast<unsigned>(time));
  transmitAndCheck("AT+SCAN" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::getDiscoveryTime(std::uint8_t& time, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+SCAN?", OkGet, off + 1, status);
  if (status != UartStatus::Ok) return;
  unsigned long v = 0;
  if (!parseUnsigned(buffer_.data() + off, 1, v)) {
    status = UartStatus::Err_Error;
    return;
  }
  time = static_cast<std::uint8_t>(v);
}

void Hm11Driver::setPIOOutputStatus(PIONumber pio, PIOOutput output, UartStatus& status) {
  const std::string i = std::to_string(static_cast<unsigned>(pio));
  const char c = toWire(output);
  if (pio == 1) {
    transmitAndCheck(std::string("AT+PIO1") + c, std::string(OkSet) + c, status);
    return;
  }
  const std::string expect = std::string("OK+PIO") + i + ":";
  transmitAndCheck("AT+PIO" + i + c, expect + c, status);
}

void Hm11Driver::getPIOOutputStatus(PIONumber pio, PIOOutput& output,
                                    UartStatus& status) {
  const std::string i = std::to_string(static_cast<unsigned>(pio));
  std::string expect;
  if (pio == 1) {
    expect = std::string(OkGet);
    transmitAndCheck("AT+PIO1?", OkGet, expect.size() + 1, status);
  } else {
    expect = std::string("OK+PIO") + i + ":";
    transmitAndCheck("AT+PIO" + i + "?", expect, expect.size() + 1, status);
  }
  if (status != UartStatus::Ok) return;
  const char c = static_cast<char>(buffer_.at(expect.size()));
  if (c == '0') {
    output = PIOOutput::Low;
  } else if (c == '1') {
    output = PIOOutput::High;
  } else {
    status = UartStatus::Err_Error;
  }
}

void Hm11Driver::getPIOsOutputStatus(PIONumbers& pios, UartStatus& status) {
  const std::string expect = "OK+PIO?";
  transmitAndCheck("AT+PIO??", expect, expect.size() + pios.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(pios.data(), buffer_.data() + expect.size(), pios.size());
  }
}

void Hm11Driver::setPIOsOutputStatus(const PIONumbers& pios, UartStatus& status) {
  const std::string s = view(pios);
  transmitAndCheck("AT+MPIO" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::setPIOCollectionRate(PIOCollectionRate rate, UartStatus& status) {
  const std::string i = std::to_string(static_cast<unsigned>(rate));
  const std::string padded = (i.size() == 1) ? "0" + i : i;
  transmitAndCheck("AT+CYC" + padded, OkGet, std::string_view(OkGet).size() + 2, status);
}

void Hm11Driver::getPIOCollectionRate(PIOCollectionRate& rate, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+CYC??", OkGet, off + 2, status);
  if (status != UartStatus::Ok) return;
  const std::size_t len = (buffer_.at(off + 1) == 0) ? 1 : 2;
  unsigned long v = 0;
  if (!parseUnsigned(buffer_.data() + off, len, v) || v > 99) {
    status = UartStatus::Err_Error;
    return;
  }
  rate = static_cast<PIOCollectionRate>(v);
}

void Hm11Driver::setPowerPinOutput(const PIONumbers& value, UartStatus& status) {
  const std::string s = view(value);
  transmitAndCheck("AT+BEFC" + s, OkGet, std::string_view(OkGet).size() + s.size(), status);
}

void Hm11Driver::getPowerPinOutput(PIONumbers& result, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+BEFC?", OkGet, off + result.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + off, result.size());
  }
}

void Hm11Driver::setConnectPinOutput(const PIONumbers& value, UartStatus& status) {
  const std::string s = view(value);
  transmitAndCheck("AT+AFTC" + s, OkGet, std::string_view(OkGet).size() + s.size(), status);
}

void Hm11Driver::getConnectPinOutput(PIONumbers& result, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+AFTC?", OkGet, off + result.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + off, result.size());
  }
}

void Hm11Driver::setPinCode(const PINType& pin, UartStatus& status) {
  const std::string s = view(pin);
  transmitAndCheck("AT+PASS" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::getPinCode(PINType& pin, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+PASS?", OkGet, off + pin.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(pin.data(), buffer_.data() + off, pin.size());
  }
}

void Hm11Driver::setBondMode(BondMode mode, UartStatus& status) {
  const char c = toWire(mode);
  transmitAndCheck(std::string("AT+TYPE") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getBondMode(BondMode& mode, UartStatus& status) {
  // The Ada reads bond mode from "AT+SHOW?" (sic).
  transmitAndCheck("AT+SHOW?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status != UartStatus::Ok) return;
  BondMode parsed{};
  if (!fromWire(static_cast<char>(buffer_.at(std::string_view(OkGet).size())), parsed)) {
    status = UartStatus::Err_Error;
    return;
  }
  mode = parsed;
}

void Hm11Driver::setSaveConnectedMAC(bool save, UartStatus& status) {
  const char c = boolToWire(!save);  // Ada inverts the value.
  transmitAndCheck(std::string("AT+SAVE") + c, std::string(OkSet) + c, status);
}

void Hm11Driver::getSaveConnectedMAC(bool& save, UartStatus& status) {
  transmitAndCheck("AT+SAVE?", OkGet, std::string_view(OkGet).size() + 1, status);
  if (status == UartStatus::Ok) {
    save = buffer_.at(std::string_view(OkGet).size()) == static_cast<std::uint8_t>('0');
  }
}

void Hm11Driver::setConnectRemoteDeviceTimeout(const ConnectTimeout& timeout,
                                               UartStatus& status) {
  const std::string s = view(timeout);
  transmitAndCheck("AT+TCON" + s, std::string(OkSet) + s, status);
}

void Hm11Driver::getConnectRemoteDeviceTimeout(ConnectTimeout& timeout,
                                                UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+TCON?", OkGet, off + timeout.size(), status);
  if (status == UartStatus::Ok) {
    std::memcpy(timeout.data(), buffer_.data() + off, timeout.size());
  }
}

// --- GATT-ish simple commands -------------------------------------------------

void Hm11Driver::setServiceUUID(const UUID& value, UartStatus& status) {
  const std::string s = view(value);
  transmitAndCheck("AT+UUID0x" + s, std::string(OkSet) + "0x" + s, status);
}

void Hm11Driver::getServiceUUID(UUID& result, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+UUID?", OkGet, off + result.size() + 2, status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + off + 2, result.size());
  }
}

void Hm11Driver::setCharacteristic(const CharacteristicType& value, UartStatus& status) {
  const std::string s = view(value);
  transmitAndCheck("AT+CHAR0x" + s, OkSet, std::string_view(OkSet).size() + 6, status);
}

void Hm11Driver::getCharacteristic(CharacteristicType& result, UartStatus& status) {
  const std::size_t off = std::string_view(OkGet).size();
  transmitAndCheck("AT+CHAR?", OkGet, off + 6, status);
  if (status == UartStatus::Ok) {
    std::memcpy(result.data(), buffer_.data() + off + 2, result.size());
  }
}

void Hm11Driver::setUseCharacteristicUUIDCount(CharacteristicUUIDCount count,
                                               UartStatus& status) {
  const std::string i = (count == CharacteristicUUIDCount::Query)
                            ? std::string("?")
                            : std::to_string(static_cast<unsigned>(count));
  transmitAndCheck("AT+FFE2" + i, std::string(OkSet) + i, status);
}

// --- Notification / data path (non-streaming) -------------------------------

void Hm11Driver::readCharacteristicNotifyResponse(UartStatus& status,
                                                  NotifyResponse& response) {
  if (status != UartStatus::Ok) return;
  const std::string sendOk = OkSendOk;
  const std::string dataEr = OkDataEr;
  const std::size_t len = sendOk.size();
  std::uint8_t buf[16] = {};
  const std::size_t n = std::min(len, sizeof(buf));
  status = port_.receive(std::span<std::uint8_t>(buf, n), kDefaultTimeoutMs);
  if (status != UartStatus::Ok) return;
  const std::string got(reinterpret_cast<const char*>(buf), n);
  if (got == sendOk) {
    response = NotifyResponse::Send_Ok;
  } else if (got == dataEr) {
    response = NotifyResponse::Data_Er;
  } else {
    response = NotifyResponse::Send_Er;
  }
}

void Hm11Driver::enableCharacteristicNotify(const HandleType& handle,
                                            UartStatus& status,
                                            NotifyResponse& response) {
  status = transmit("AT+NOTIFY_ON" + view(handle));
  readCharacteristicNotifyResponse(status, response);
}

void Hm11Driver::disableCharacteristicNotify(const HandleType& handle,
                                             UartStatus& status,
                                             NotifyResponse& response) {
  status = transmit("AT+NOTIFYOFF" + view(handle));
  readCharacteristicNotifyResponse(status, response);
}

void Hm11Driver::readCharacteristicNotify(const HandleType& handle,
                                          UartStatus& status,
                                          NotifyResponse& response) {
  status = transmit("AT+READDATA" + view(handle));
  readCharacteristicNotifyResponse(status, response);
}

void Hm11Driver::setMethodAndCharacteristicHandle(const HandleType& handle,
                                                  SendDataMethod method,
                                                  UartStatus& status) {
  const std::string m = std::string(sendDataMethodToWire(method));
  transmitAndCheck("AT+SET_WAY" + m + view(handle), OkSendOk, status);
}

void Hm11Driver::sendDataToCharacteristic(const HandleType& handle,
                                          SendDataCharacteristic method,
                                          std::span<const std::uint8_t> data,
                                          UartStatus& status) {
  const std::string m = std::string(sendDataCharacteristicToWire(method));
  status = transmit("AT+SEND_DATA" + m + view(handle), data);
}


// --- Streaming (As_Stream) operations ---------------------------------------
// Ports of the Ada Scan / Scan_iBeacon / Find_*_UUID family. All of them share
// the same shape: transmit the command, receive the device response as a
// stream through the configured ReceiveHandler (which fills the circular
// response buffer), then poll the injected LastReadPositionHandler for the
// write position of the ring. The parse loop consumes whole records as they
// become available; when fewer bytes are present than a record needs, it waits
// for the next poll instead of spinning (the Ada original spun in place).
//
// Ada's circular-buffer helpers are reused via ResponseBuffer: start_with ==
// Start_With, find == Find, calc_length == Calc_Lenght, move_forward == Move,
// append == Append, copy_string == Copy. Ada indices are 1-based; everything
// here is 0-based and positions are kept modulo kCapacity.

namespace {
constexpr std::size_t kRingCapacity = ResponseBuffer::kCapacity;
constexpr std::string_view kCrlf = "\r\n";
constexpr std::size_t kStarHeaderLength = 56;  // 56 '*' bytes frame UUID dumps

std::size_t advanceRing(std::size_t pos, std::size_t n) {
  pos += n;
  if (pos >= kRingCapacity) pos %= kRingCapacity;
  return pos;
}

std::size_t lastIndexOf(std::size_t zero) {
  return (zero + kRingCapacity - 1) % kRingCapacity;
}
}  // namespace

void Hm11Driver::streamLoop(const std::function<bool(std::size_t zero, std::size_t length)>& step,
                            std::size_t& pos, bool& streamClosed,
                            std::uint32_t timeoutMs, UartStatus& status) {
  using clock = std::chrono::steady_clock;
  const auto idleBudget = std::chrono::milliseconds(timeoutMs);
  auto lastProgress = clock::now();
  std::size_t lastZero = static_cast<std::size_t>(-1);
  for (;;) {
    std::size_t zero = 0;
    bool closed = false;
    lastReadPosition_(closed, zero);
    streamClosed = closed;
    if (closed) return;
    zero %= kRingCapacity;
    const std::size_t posBefore = pos;
    if (!step(zero, buffer_.calc_length(pos, zero))) return;
    if (zero != lastZero || pos != posBefore) {
      lastZero = zero;
      lastProgress = clock::now();
    } else if (clock::now() - lastProgress >= idleBudget) {
      status = UartStatus::Err_Timeout;
      streamClosed = false;
      return;
    }
    std::this_thread::yield();
  }
}

void Hm11Driver::drainStream(std::uint32_t timeoutMs, UartStatus& status) {
  UartStatus drain = UartStatus::Ok;
  try {
    receiveInto(buffer_.data(), buffer_.size(), timeoutMs, /*asStream=*/false, drain);
  } catch (...) {
    drain = UartStatus::Err_Error;
  }
  if (status == UartStatus::Ok) status = drain;
}

void Hm11Driver::scan(const DiscoveredCallback& callback, std::uint32_t timeoutMs,
                      UartStatus& status) {
  constexpr std::string_view kOkDiscs = OkDiscs;
  constexpr std::string_view kOkDisc = OkDisc;
  constexpr std::string_view kOkName = OkName;
  constexpr std::string_view kOkRssi = OkRssi;
  constexpr std::string_view kOkDiscEnd = OkDiscEnd;
  constexpr std::size_t kMinPrefix = 8;

  if (!lastReadPosition_) {
    status = UartStatus::Err_Error;
    return;
  }

  struct Discovered {
    char id = ' ';
    MACAddress mac{};
    bool present = false;
    std::string name;
    std::string rssi;
  };
  Discovered info;

  const auto fireCallback = [&]() {
    if (!info.present) return;
    callback(info.id, info.mac, info.name, info.rssi);
    info = Discovered{};
  };

  status = transmit("AT+DISC?");
  if (status != UartStatus::Ok) return;

  receiveInto(buffer_.data(), buffer_.size(), timeoutMs, /*asStream=*/true, status);

  std::size_t pos = 0;
  ScanStage kind = ScanStage::Selection;
  bool streamClosed = false;

  auto step = [&](std::size_t zero, std::size_t length) -> bool {
    const std::size_t last = lastIndexOf(zero);
    while (length != 0) {
      if (buffer_.start_with(kOkDiscEnd, pos, last)) return false;  // hard end marker

      switch (kind) {
        case ScanStage::Selection: {
          if (length < kMinPrefix) return true;  // wait for more bytes
          bool matched = false;
          if (buffer_.start_with(kOkDiscs, pos, last)) {
            length = buffer_.move_forward(pos, kOkDiscs.size(), zero);
            matched = true;
          } else if (buffer_.start_with(kOkDisc, pos, last)) {
            length = buffer_.move_forward(pos, kOkDisc.size(), zero);
            kind = ScanStage::MAC;
            matched = true;
          } else if (buffer_.start_with(kOkName, pos, last)) {
            length = buffer_.move_forward(pos, kOkName.size(), zero);
            kind = ScanStage::Name;
            matched = true;
          } else if (buffer_.start_with(kOkRssi, pos, last)) {
            length = buffer_.move_forward(pos, kOkRssi.size(), zero);
            kind = ScanStage::RSSI;
            matched = true;
          }
          if (!matched) {
            // No known prefix but enough bytes buffered: skip one byte to resync.
            pos = advanceRing(pos, 1);
            length = buffer_.calc_length(pos, zero);
          }
          break;
        }
        case ScanStage::MAC: {
          fireCallback();  // close out any previous record before starting a new one
          constexpr std::size_t kMacLen = MACAddress{}.size();
          if (length < kMacLen) return true;  // wait for the full address
          buffer_.copy_out(reinterpret_cast<std::uint8_t*>(info.mac.data()), kMacLen, pos);
          info.present = true;
          length = buffer_.move_forward(pos, kMacLen, zero);
          kind = ScanStage::Selection;
          break;
        }
        case ScanStage::Name:
        case ScanStage::RSSI: {
          const bool isName = (kind == ScanStage::Name);
          std::string& acc = isName ? info.name : info.rssi;
          const std::size_t cap = isName ? MaxNameLength : MaxRssiLength;
          const std::size_t eon = buffer_.find(kCrlf, pos, last);
          if (eon == ResponseBuffer::kNotFound) {
            // Hold back a trailing CR: it may be half of the CRLF terminator,
            // so wait for the next byte before consuming it.
            std::size_t avail = buffer_.calc_length(pos, zero);
            if (avail != 0 && buffer_.at(last) == '\r') --avail;
            if (avail != 0) {
              const std::size_t endPos = (pos + avail - 1) % kRingCapacity;
              buffer_.append(acc, pos, endPos);
              if (acc.size() > cap) acc.resize(cap);
              pos = (pos + avail) % kRingCapacity;
            }
            length = 0;
          } else {
            if (eon != pos) {
              buffer_.append(acc, pos, (eon + kRingCapacity - 1) % kRingCapacity);
              if (acc.size() > cap) acc.resize(cap);
            }
            pos = advanceRing(eon, kCrlf.size());
            kind = ScanStage::Selection;
            length = buffer_.calc_length(pos, zero);
          }
          break;
        }
      }
    }
    return true;
  };

  try {
    streamLoop(step, pos, streamClosed, timeoutMs, status);
    if (status == UartStatus::Ok) fireCallback();
  } catch (...) {
    streamClosed = false;  // force the stop-stream drain below
    status = UartStatus::Err_Error;
  }

  if (!streamClosed) drainStream(timeoutMs, status);
}

void Hm11Driver::scanIBeacon(const DiscoveredIBeaconCallback& callback,
                             std::uint32_t timeoutMs, UartStatus& status) {
  // Wire format, mirroring the Ada Scan_iBeacon: a one-time "OK+DISCS" hello,
  // then one record per discovered beacon ("OK+DISC" + a 66-byte payload:
  // 8 factory ID + 32 UUID + 10 major/minor/measured power + 12 MAC +
  // 4 RSSI, all ASCII), terminated by "OK+DISCE". The callback receives the
  // 66-byte payload (P0..P4). The Ada constants for this path are internally
  // inconsistent (Discovered_iBeacon_Lenght = 74 counts the hello prefix, and
  // the Copy/Move offsets do not line up), so this port implements the
  // self-consistent reading: hello (8), then repeated 7 + 66 byte records.
  constexpr std::string_view kOkDiscEnd = OkDiscEnd;
  constexpr std::string_view kOkDiscs = OkDiscs;
  constexpr std::string_view kOkDisc = OkIBeacon;  // "OK+DISC" (no trailing ':')
  constexpr std::size_t kPayloadLength = 8 + 32 + 10 + 12 + 4;  // 66
  constexpr std::size_t kRecordLength = kOkDisc.size() + kPayloadLength;  // 73
  constexpr std::size_t kMinPrefix = kOkDiscEnd.size();  // 8, longest marker

  if (!lastReadPosition_) {
    status = UartStatus::Err_Error;
    return;
  }

  status = transmit("AT+DISI?");
  if (status != UartStatus::Ok) return;

  receiveInto(buffer_.data(), buffer_.size(), timeoutMs, /*asStream=*/true, status);

  std::size_t pos = 0;
  bool streamClosed = false;

  auto step = [&](std::size_t zero, std::size_t length) -> bool {
    const std::size_t last = lastIndexOf(zero);
    while (length >= kMinPrefix) {
      if (buffer_.start_with(kOkDiscEnd, pos, last)) return false;
      if (buffer_.start_with(kOkDiscs, pos, last)) {
        length = buffer_.move_forward(pos, kOkDiscs.size(), zero);
        continue;
      }
      if (buffer_.start_with(kOkDisc, pos, last)) {
        if (length < kRecordLength) return true;  // wait for the rest of the record
        const std::string device =
            buffer_.copy_string(kPayloadLength, advanceRing(pos, kOkDisc.size()));
        callback(device);
        length = buffer_.move_forward(pos, kRecordLength, zero);
        continue;
      }
      // Unrecognized byte: skip one to guarantee forward progress.
      pos = advanceRing(pos, 1);
      length = buffer_.calc_length(pos, zero);
    }
    return true;
  };

  try {
    streamLoop(step, pos, streamClosed, timeoutMs, status);
  } catch (...) {
    streamClosed = false;
    status = UartStatus::Err_Error;
  }

  if (!streamClosed) drainStream(timeoutMs, status);
}

void Hm11Driver::streamUuidRecords(const std::function<void(std::string_view)>& callback,
                                   std::size_t recordLength,
                                   std::uint32_t timeoutMs,
                                   UartStatus& status) {
  constexpr std::string_view kHeader(
      "********************************************************", kStarHeaderLength);

  if (!lastReadPosition_) {
    status = UartStatus::Err_Error;
    return;
  }

  receiveInto(buffer_.data(), buffer_.size(), timeoutMs, /*asStream=*/true, status);

  std::size_t pos = 0;
  bool started = false;
  bool streamClosed = false;

  auto step = [&](std::size_t zero, std::size_t length) -> bool {
    const std::size_t last = lastIndexOf(zero);
    while (length != 0) {
      if (buffer_.at(pos) == static_cast<std::uint8_t>('*')) {
        if (length < kStarHeaderLength) return true;  // wait for the full header
        if (buffer_.start_with(kHeader, pos, last)) {
          if (started) return false;  // second header terminates the dump
          started = true;
          length = buffer_.move_forward(pos, kStarHeaderLength, zero);
          continue;
        }
        // Full window but not a header: skip one byte to keep moving.
        pos = advanceRing(pos, 1);
        length = buffer_.calc_length(pos, zero);
        continue;
      }
      if (buffer_.start_with(kCrlf, pos, last)) {
        length = buffer_.move_forward(pos, kCrlf.size(), zero);
        continue;
      }
      if (length < recordLength) return true;  // wait for the rest of the record
      const std::string record = buffer_.copy_string(recordLength, pos);
      callback(record);
      length = buffer_.move_forward(pos, recordLength, zero);
    }
    return true;
  };

  try {
    streamLoop(step, pos, streamClosed, timeoutMs, status);
  } catch (...) {
    streamClosed = false;
    status = UartStatus::Err_Error;
  }

  if (!streamClosed) drainStream(timeoutMs, status);
}

void Hm11Driver::readCharacteristicUUID(const CharacteristicUUIDCallback& callback,
                                        std::uint32_t timeoutMs,
                                        UartStatus& status) {
  streamUuidRecords([&callback](std::string_view record) { callback(record); },
                    /*recordLength=*/24, timeoutMs, status);
}

void Hm11Driver::findAllServicesUUID(const ServiceUUIDCallback& callback,
                                     std::uint32_t timeoutMs,
                                     UartStatus& status) {
  status = transmit("AT+FINDSERVICES?");
  if (status != UartStatus::Ok) return;
  streamUuidRecords([&callback](std::string_view record) { callback(record); },
                    /*recordLength=*/14, timeoutMs, status);
}

void Hm11Driver::findAllCharacteristicUUID(const CharacteristicUUIDCallback& callback,
                                           std::uint32_t timeoutMs,
                                           UartStatus& status) {
  status = transmit("AT+FINDALLCHARS?");
  if (status != UartStatus::Ok) return;
  readCharacteristicUUID(callback, timeoutMs, status);
}

void Hm11Driver::findCharacteristicUUID(const HandleType& from, const HandleType& to,
                                        const CharacteristicUUIDCallback& callback,
                                        std::uint32_t timeoutMs,
                                        UartStatus& status) {
  status = transmit(std::string("AT+CHAR") + view(from) + view(to) + "?");
  if (status != UartStatus::Ok) return;
  readCharacteristicUUID(callback, timeoutMs, status);
}


}  // namespace hm11
