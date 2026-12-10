// HM-11/CC2541 BLE UART driver — public types.
// Original C++20 translation of the Ada driver reference; no Ada code is compiled.
#ifndef HM11_TYPES_HPP
#define HM11_TYPES_HPP

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>

namespace hm11 {

// --- HAL-level enums (mirror HAL.UART) ---

enum class UartStatus : std::uint8_t { Ok = 0, Err_Error, Err_Timeout, Busy };

enum class UartDataSize : std::uint8_t { Data_Size_8b, Data_Size_9b };

// --- Fixed-width protocol value types ---
// Fixed-size hex/digit character arrays used by the AT protocol. Each is a
// std::array of the corresponding character type; implicit conversion to
// std::string_view is provided for convenience.

using HexCharacter = char;    // '0'..'F'
using DigitCharacter = char;  // '0'..'9'

template <std::size_t N>
using BoundedString = std::array<char, N>;

using AdvertisingFlag = BoundedString<2>;         // 0x00~0xFF
using AdvertisingTemperatureType = BoundedString<2>;
using MACAddress = BoundedString<12>;
using UUID = BoundedString<4>;
using HandleType = BoundedString<4>;
using HumiInformation = BoundedString<2>;
using iBeaconUUID = BoundedString<32>;
using VersionType = BoundedString<4>;
using MeasuredPower = BoundedString<2>;
using WorkInterval = BoundedString<2>;
using ModuleNameString = BoundedString<12>;  // not fixed; see Hm11Driver
using PIONumbers = BoundedString<3>;         // "000".."3FF"
using PINType = BoundedString<6>;
using ConnectTimeout = BoundedString<6>;
using InternalTemperatureType = BoundedString<7>;
using AdvertisementData = BoundedString<12>;
using CharacteristicType = BoundedString<4>;

// --- Enums mapped onto the wire protocol ---

enum class Role : std::uint8_t { Peripheral = 0, Central = 1 };

enum class AdvertisingInterval : std::uint8_t {
  ms_100 = 0, ms_211, ms_252, ms_318, ms_417, ms_546, ms_760, ms_852,
  ms_1022, ms_1285, ms_2000, ms_3000, ms_4000, ms_5000, ms_6000, ms_7000
};

enum class AdvertisingType : std::uint8_t {
  Advertising_ScanResponse_Connectable = 0,
  Last_Device_Connect,
  Advertising_ScanResponse,
  Advertising
};

enum class AdvertisingMode : std::uint8_t { Normal_Advertising = 0, Reliable_Advertising = 1 };

enum class MACAddressType : std::uint8_t {
  Normal_Address,
  Static_MAC,
  Static_Random_MAC,
  Random_MAC
};

// Ada Write_Method (hm11.ads:107). No Ada operation references it and it has no wire
// encoding; it is retained solely as an Ada-legacy declaration. Characteristic-level
// write mode is SendDataMethod / SendDataCharacteristic instead.
enum class WriteMethod : std::uint8_t { Write = 0, Write_Without_Response = 1 };

enum class UARTBaudRate : std::uint8_t {
  BR_9600 = 0, BR_19200, BR_38400, BR_57600, BR_115200,
  BR_4800, BR_2400, BR_1200, BR_230400
};

enum class LinkLayerConnectionInterval : std::uint8_t {
  ms_7 = 0, ms_10, ms_15, ms_20, ms_25, ms_30, ms_35, ms_40, ms_45, ms_4000
};

using LayerConnectionLatency = std::uint8_t;  // 0..4

enum class ConnectionSupervisionTimeout : std::uint8_t {
  ms_100 = 0, ms_1000, ms_2000, ms_3000, ms_4000, ms_5000, ms_6000
};

enum class ConnectResult : std::uint8_t {
  Connecting, Connected, Connect_Error, Connect_Fail, No_Address, Other_Error
};

using DiscoveredIndex = std::uint8_t;  // 0..5

enum class iBeaconDeployMode : std::uint8_t { Broadcast_Scanning = 0, Only_Broadcast = 1 };

enum class NotifyResponse : std::uint8_t { Send_Ok, Send_Er, Data_Er };

enum class SendDataMethod : std::uint8_t { Write, Write_Without_Response, Indicate, Notify };
enum class SendDataCharacteristic : std::uint8_t { Write, Write_Without_Response };

enum class CharacteristicUUIDCount : std::uint8_t {
  Query = 0, One = 1, One_And_Next = 2, One_And_Prev = 3
};

enum class RXGain : std::uint8_t { No = 0, Open = 1 };

enum class WorkType : std::uint8_t { Start_Immediately = 0, Respond_AT_Command = 1 };

enum class WorkMode : std::uint8_t {
  Transmission_Mode = 0, PIO_Collection_Mode, Remote_Control_Mode
};

enum class NotifyMode : std::uint8_t { Without_Address = 0, With_Address = 1 };

enum class OutputPower : std::uint8_t { Normal_Power = 0, Max_Power = 1 };

enum class ParityBit : std::uint8_t { None = 0, Odd = 1, Even = 2 };

using PIONumber = std::uint8_t;  // 1..3

enum class PIOOutput : std::uint8_t { Low = 0, High = 1 };

enum class ModulePower : std::uint8_t { Dbm_Minus_23 = 0, Dbm_Minus_6, Dbm_0, Dbm_6 };

using PIOCollectionRate = std::uint8_t;  // 0..99, seconds
using DiscoveryTime = std::uint8_t;      // 1..9

enum class StopBit : std::uint8_t { One_Stop_Bit = 0, Two_Stop_Bit = 1 };

enum class SensorType : std::uint8_t { None = 0, DHT11, DS18B20 };

enum class ShowDeviceInformation : std::uint8_t {
  Dont_Show = 0, Show_Name, Show_RSSI, Show_RSSI_And_Name
};

using TemperatureType = std::uint8_t;  // 0..120
using HumidityType = std::uint8_t;     // 0..100

enum class BondMode : std::uint8_t {
  Not_Need_PIN = 0, Auth_Not_Need_PIN, Auth_With_PIN, Auth_And_Bonded
};

enum class UARTSleepType : std::uint8_t { Can_Wake_Up_Through_UART = 0, Shutdown_UART = 1 };

using UARTTimeout = std::uint32_t;  // milliseconds

constexpr std::size_t MaxNameLength = 248;
constexpr std::size_t MaxRssiLength = 4;
constexpr std::size_t DiscoveredLength =
    8 + 8 + MACAddress{}.size() + 8 + MaxNameLength + 2 + 8 + MaxRssiLength + 2;
constexpr std::size_t DiscoveredIBeaconLength = 8 + 8 + 32 + 10 + 12 + 4;
constexpr std::size_t MaxMessageLength = DiscoveredLength;

// Protocol string constants (exact bytes from the Ada source).
inline constexpr char OkGet[] = "OK+Get:";
inline constexpr char OkSet[] = "OK+Set:";
inline constexpr char OkConn[] = "OK+CONN";
inline constexpr char OkLost[] = "OK+LOST";
inline constexpr char OkDiscs[] = "OK+DISCS";
inline constexpr char OkDisc[] = "OK+DISC:";
inline constexpr char OkIBeacon[] = "OK+DISC";
inline constexpr char OkName[] = "OK+NAME:";
inline constexpr char OkRssi[] = "OK+RSSI:";
inline constexpr char OkDiscEnd[] = "OK+DISCE";
inline constexpr char OkSendOk[] = "OK+SEND-OK";
inline constexpr char OkDataEr[] = "OK+DATA-ER";

inline constexpr char WhenConnectedMessage[] = "OK+CONN";
inline constexpr char WhenDisconnectedMessage[] = "OK+LOST";

// Fixed-size-array helpers.
template <std::size_t N>
constexpr bool boundedEquals(const BoundedString<N>& a, std::string_view b) {
  return b.size() == N && std::equal(a.begin(), a.end(), b.begin());
}

template <std::size_t N>
constexpr std::string_view boundedView(const BoundedString<N>& v) {
  return std::string_view(v.data(), N);
}

template <std::size_t N>
constexpr BoundedString<N> boundedFrom(std::string_view s) {
  BoundedString<N> out{};
  for (std::size_t i = 0; i < N && i < s.size(); ++i) out[i] = s[i];
  return out;
}

// --- Streaming callback types -------------------------------------------------
// Signatures mirror the Ada Discovered_Callback / Discovered_iBeacon_Callback /
// Service_UUID_Callback / Characteristic_UUID_Callback access-to-procedure types.

using DiscoveredCallback = std::function<void(char id, const MACAddress& mac,
                                              std::string_view name,
                                              std::string_view rssi)>;
// Called when Scan discovers a device. Name and RSSI may be empty depending on
// Set_Show_Device_Information_When_Discovery. The `id` is the Raw byte captured
// in the Ada driver's Discovered_Info record (never set by the current Ada
// firmware parser, defaults to ' ').

using DiscoveredIBeaconCallback = std::function<void(std::string_view device)>;
// `device` has the format P0:P1:P2:P3:P4 where P0 is 8 bytes (factory ID),
// P1 is 32 bytes (iBeacon UUID), P2 is 10 bytes (major/minor/measured power),
// P3 is 12 bytes (MAC address), P4 is 4 bytes (RSSI). All ASCII.

using ServiceUUIDCallback = std::function<void(std::string_view service)>;
// `service` is [P1]:[P2]:[P3] — 4-byte start handle, 4-byte end handle,
// 4-byte 16-bit UUID, all ASCII.

using CharacteristicUUIDCallback = std::function<void(std::string_view characteristic)>;
// `characteristic` is [P1]:[P2]:[P3] — 4-byte handle, 14-byte properties,
// 4-byte UUID, all ASCII.

enum class ScanStage : std::uint8_t { Selection, MAC, Name, RSSI };

}  // namespace hm11

#endif  // HM11_TYPES_HPP
