// HM-11/CC2541 BLE UART driver — enum <-> wire-format mapping tables.
// Wire encodings are the exact ASCII codes used by the AT firmware.
#ifndef HM11_PROTOCOL_HPP
#define HM11_PROTOCOL_HPP

#include <array>
#include <cstddef>
#include <string_view>

#include "hm11/types.hpp"

namespace hm11 {

template <std::size_t N>
constexpr char wireChar(const std::array<char, N>& table, std::size_t index) {
  return index < N ? table[index] : '\0';
}

template <typename E, std::size_t N>
constexpr char wireEncode(const std::array<char, N>& table, E value) {
  const std::size_t index = static_cast<std::size_t>(value);
  return index < N ? table[index] : '\0';
}

template <typename E, std::size_t N>
constexpr bool wireDecode(char ch, const std::array<char, N>& table, E& out) {
  for (std::size_t i = 0; i < N; ++i) {
    if (table[i] == ch) {
      out = static_cast<E>(i);
      return true;
    }
  }
  return false;
}

constexpr std::array<char, 16> kAdvertisingIntervalChars = {
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};
constexpr std::array<char, 4> kAdvertisingTypeChars = {'0', '1', '2', '3'};
constexpr std::array<char, 2> kAdvertisingModeChars = {'0', '1'};
constexpr std::array<char, 9> kUartBaudRateChars = {'0', '1', '2', '3', '4',
                                                    '5', '6', '7', '8'};
constexpr std::array<char, 10> kLinkLayerConnectionIntervalChars = {
    '0', '1', '2', '3', '4', '5', '6', '7', '8', '9'};
constexpr std::array<char, 7> kConnectionSupervisionTimeoutChars = {
    '0', '1', '2', '3', '4', '5', '6'};
constexpr std::array<char, 3> kWorkModeChars = {'0', '1', '2'};
constexpr std::array<char, 2> kWorkTypeChars = {'0', '1'};
constexpr std::array<char, 2> kNotifyModeChars = {'0', '1'};
constexpr std::array<char, 2> kOutputPowerChars = {'0', '1'};
constexpr std::array<char, 3> kParityBitChars = {'0', '1', '2'};
constexpr std::array<char, 4> kModulePowerChars = {'0', '1', '2', '3'};
constexpr std::array<char, 4> kBondModeChars = {'0', '1', '2', '3'};
constexpr std::array<char, 2> kUartSleepTypeChars = {'0', '1'};
constexpr std::array<char, 3> kSensorTypeChars = {'0', '1', '2'};
constexpr std::array<char, 4> kShowDeviceInformationChars = {'0', '1', '2', '3'};
constexpr std::array<char, 2> kStopBitChars = {'0', '1'};
constexpr std::array<char, 2> kRXGainChars = {'0', '1'};
constexpr std::array<char, 2> kRoleChars = {'0', '1'};
// MAC address type uses letters/digits, not a plain integer position.
constexpr std::array<char, 4> kMACAddressTypeChars = {'N', '0', '1', '2'};

constexpr char toWire(AdvertisingInterval v) { return wireEncode(kAdvertisingIntervalChars, v); }
constexpr bool fromWire(char c, AdvertisingInterval& out) { return wireDecode(c, kAdvertisingIntervalChars, out); }
constexpr char toWire(AdvertisingType v) { return wireEncode(kAdvertisingTypeChars, v); }
constexpr bool fromWire(char c, AdvertisingType& out) { return wireDecode(c, kAdvertisingTypeChars, out); }
constexpr char toWire(AdvertisingMode v) { return wireEncode(kAdvertisingModeChars, v); }
constexpr bool fromWire(char c, AdvertisingMode& out) { return wireDecode(c, kAdvertisingModeChars, out); }
constexpr char toWire(UARTBaudRate v) { return wireEncode(kUartBaudRateChars, v); }
constexpr bool fromWire(char c, UARTBaudRate& out) { return wireDecode(c, kUartBaudRateChars, out); }
constexpr char toWire(LinkLayerConnectionInterval v) { return wireEncode(kLinkLayerConnectionIntervalChars, v); }
constexpr bool fromWire(char c, LinkLayerConnectionInterval& out) { return wireDecode(c, kLinkLayerConnectionIntervalChars, out); }
constexpr char toWire(ConnectionSupervisionTimeout v) { return wireEncode(kConnectionSupervisionTimeoutChars, v); }
constexpr bool fromWire(char c, ConnectionSupervisionTimeout& out) { return wireDecode(c, kConnectionSupervisionTimeoutChars, out); }
constexpr char toWire(WorkMode v) { return wireEncode(kWorkModeChars, v); }
constexpr bool fromWire(char c, WorkMode& out) { return wireDecode(c, kWorkModeChars, out); }
constexpr char toWire(WorkType v) { return wireEncode(kWorkTypeChars, v); }
constexpr bool fromWire(char c, WorkType& out) { return wireDecode(c, kWorkTypeChars, out); }
constexpr char toWire(NotifyMode v) { return wireEncode(kNotifyModeChars, v); }
constexpr bool fromWire(char c, NotifyMode& out) { return wireDecode(c, kNotifyModeChars, out); }
constexpr char toWire(OutputPower v) { return wireEncode(kOutputPowerChars, v); }
constexpr bool fromWire(char c, OutputPower& out) { return wireDecode(c, kOutputPowerChars, out); }
constexpr char toWire(ParityBit v) { return wireEncode(kParityBitChars, v); }
constexpr bool fromWire(char c, ParityBit& out) { return wireDecode(c, kParityBitChars, out); }
constexpr char toWire(ModulePower v) { return wireEncode(kModulePowerChars, v); }
constexpr bool fromWire(char c, ModulePower& out) { return wireDecode(c, kModulePowerChars, out); }
constexpr char toWire(BondMode v) { return wireEncode(kBondModeChars, v); }
constexpr bool fromWire(char c, BondMode& out) { return wireDecode(c, kBondModeChars, out); }
constexpr char toWire(UARTSleepType v) { return wireEncode(kUartSleepTypeChars, v); }
constexpr bool fromWire(char c, UARTSleepType& out) { return wireDecode(c, kUartSleepTypeChars, out); }
constexpr char toWire(SensorType v) { return wireEncode(kSensorTypeChars, v); }
constexpr bool fromWire(char c, SensorType& out) { return wireDecode(c, kSensorTypeChars, out); }
constexpr char toWire(ShowDeviceInformation v) { return wireEncode(kShowDeviceInformationChars, v); }
constexpr bool fromWire(char c, ShowDeviceInformation& out) { return wireDecode(c, kShowDeviceInformationChars, out); }
constexpr char toWire(StopBit v) { return wireEncode(kStopBitChars, v); }
constexpr bool fromWire(char c, StopBit& out) { return wireDecode(c, kStopBitChars, out); }
constexpr char toWire(RXGain v) { return wireEncode(kRXGainChars, v); }
constexpr bool fromWire(char c, RXGain& out) { return wireDecode(c, kRXGainChars, out); }
constexpr char toWire(Role v) { return wireEncode(kRoleChars, v); }
constexpr bool fromWire(char c, Role& out) { return wireDecode(c, kRoleChars, out); }
constexpr char toWire(MACAddressType v) { return wireEncode(kMACAddressTypeChars, v); }
constexpr char toWire(PIOOutput v) { return wireEncode(kStopBitChars, v); }
constexpr bool fromWire(char c, PIOOutput& out) { return wireDecode(c, kStopBitChars, out); }
constexpr bool fromWire(char c, MACAddressType& out) { return wireDecode(c, kMACAddressTypeChars, out); }

// Send_Data_Method / Send_Data_Characteristic two-character codes.
constexpr std::string_view sendDataMethodToWire(SendDataMethod v) {
  switch (v) {
    case SendDataMethod::Write: return "WR";
    case SendDataMethod::Write_Without_Response: return "WN";
    case SendDataMethod::Indicate: return "IN";
    case SendDataMethod::Notify: return "NO";
  }
  return {};
}
constexpr std::string_view sendDataCharacteristicToWire(SendDataCharacteristic v) {
  switch (v) {
    case SendDataCharacteristic::Write: return "WR";
    case SendDataCharacteristic::Write_Without_Response: return "WN";
  }
  return {};
}

// Connect result character as sent by the module in response to a connect
// command (e.g. "OK+CONN" + this char).
constexpr ConnectResult connectResultFromWire(char c) {
  switch (c) {
    case 'L': return ConnectResult::Connecting;
    case 'E': return ConnectResult::Connect_Error;
    case 'F': return ConnectResult::Connect_Fail;
    case 'N': return ConnectResult::No_Address;
    case ' ':
    case '\0':
    case '0':
    case '1':
    case '2':
    case '3':
    case '4':
    case '5': return ConnectResult::Connected;
    default: return ConnectResult::Other_Error;
  }
}

inline constexpr char kBoolTrue = '1';
inline constexpr char kBoolFalse = '0';
constexpr char boolToWire(bool v) { return v ? kBoolTrue : kBoolFalse; }

}  // namespace hm11

#endif  // HM11_PROTOCOL_HPP
