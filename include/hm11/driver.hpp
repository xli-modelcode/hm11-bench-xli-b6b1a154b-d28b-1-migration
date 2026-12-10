// HM-11/CC2541 BLE UART driver — driver class (AT command layer).
// Translation of the Ada HM11 package. Streaming operations (Scan, Find_*,
// UUID streaming) are intentionally not included yet (stage 3).
//
// Conventions mirror the Ada original:
//  - status is an out-parameter; on entry the callee overwrites it.
//  - getters use out-parameters; functions returning std::string return "" on failure.
//  - timeouts are milliseconds; the default receive path uses 1000 ms like the Ada.
#ifndef HM11_DRIVER_HPP
#define HM11_DRIVER_HPP

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <functional>

#include "hm11/protocol.hpp"
#include "hm11/response_buffer.hpp"
#include "hm11/types.hpp"
#include "hm11/uart.hpp"

namespace hm11 {

// Parse an unsigned decimal from [data, data+len). Returns false on empty
// input or any non-digit byte.
bool parseUnsigned(const std::uint8_t* data, std::size_t len, unsigned long& out);

class Hm11Driver {
 public:
  static constexpr std::size_t kResponseLength = ResponseBuffer::kCapacity;
  static constexpr std::uint32_t kDefaultTimeoutMs = 1000;

  Hm11Driver(IUartPort& port, ReceiveHandler receive = defaultReceiveHandler,
             LastReadPositionHandler lastReadPosition = {});

  Hm11Driver(const Hm11Driver&) = delete;
  Hm11Driver& operator=(const Hm11Driver&) = delete;

  IUartPort& port() { return port_; }
  ResponseBuffer& buffer() { return buffer_; }

  // --- Low-level plumbing ---------------------------------------------------

  UartStatus transmit(std::string_view command);
  UartStatus transmit(std::string_view command, std::span<const std::uint8_t> data);

  // Compares the first expect.size() bytes at `received` against expect.
  // On mismatch or short buffer, status becomes UartStatus::Err_Error when it
  // was Ok on entry.
  static void checkResponse(const std::uint8_t* received, std::size_t length,
                            std::string_view expect, UartStatus& status);

  // Transmit, then receive exactly `length` bytes into the response buffer and
  // check the first expect.size() bytes. This is the Ada Transmit_And_Check.
  UartStatus transmitAndCheck(std::string_view command, std::string_view expect,
                              std::size_t length, UartStatus& status);
  // Convenience: receive exactly expect.size() bytes.
  UartStatus transmitAndCheck(std::string_view command, std::string_view expect,
                              UartStatus& status);

  // --- Test / utility commands ----------------------------------------------

  void test(UartStatus& status);
  std::string softwareVersion(UartStatus& status);
  void disconnect(UartStatus& status);
  void sleep(UartStatus& status);
  void wakeUp(UartStatus& status);
  void reset(UartStatus& status);    // AT+RENEW
  void restart(UartStatus& status);  // AT+RESET
  void startWorking(UartStatus& status);
  void clearLastConnectedAddress(UartStatus& status);
  void removeBondInformation(UartStatus& status);

  // --- Connection -------------------------------------------------------------

  void connectLastDevice(ConnectResult& result, UartStatus& status);
  void connect(MACAddressType macType, const MACAddress& address,
               ConnectResult& result, UartStatus& status);
  void connect(DiscoveredIndex index, ConnectResult& result, UartStatus& status);

  // --- Role / device info -----------------------------------------------------

  void setRole(Role value, UartStatus& status);
  void getRole(Role& result, UartStatus& status);
  void getMacAddress(MACAddress& result, UartStatus& status);
  void getLastConnectedDeviceAddress(MACAddress& result, UartStatus& status);

  // --- Advertising -------------------------------------------------------------

  void setAdvertisingInterval(AdvertisingInterval value, UartStatus& status);
  void getAdvertisingInterval(AdvertisingInterval& result, UartStatus& status);
  void setAdvertisingType(AdvertisingType value, UartStatus& status);
  void getAdvertisingType(AdvertisingType& result, UartStatus& status);
  void setReliableAdvertisingMode(AdvertisingMode mode, UartStatus& status);
  void getReliableAdvertisingMode(AdvertisingMode& mode, UartStatus& status);
  void setAdvertisingFlag(const AdvertisingFlag& flag, UartStatus& status);
  void setModuleAdvertisementData(const AdvertisementData& data, UartStatus& status);

  // --- White list ---------------------------------------------------------------

  void setWhiteListSwitch(bool value, UartStatus& status);
  void getWhiteListSwitch(bool& result, UartStatus& status);
  void setWhiteListMacAddresses(std::uint8_t index, const MACAddress& value,
                                UartStatus& status);
  void getWhiteListMacAddress(std::uint8_t index, MACAddress& result,
                              UartStatus& status);

  // --- Battery -----------------------------------------------------------------

  void setBatteryMonitorSwitch(bool value, UartStatus& status);
  void getBatteryMonitorSwitch(bool& result, UartStatus& status);
  void setBatteryInformation(unsigned percent, UartStatus& status);
  void queryBatteryInformation(unsigned& result, UartStatus& status);

  // --- UART ---------------------------------------------------------------------

  void setUartBaudRate(UARTBaudRate value, UartStatus& status);
  void getUartBaudRate(UARTBaudRate& result, UartStatus& status);
  void setUartFlowControlSwitch(bool value, UartStatus& status);
  void getUartFlowControlSwitch(bool& result, UartStatus& status);
  void setUartSleepType(UARTSleepType value, UartStatus& status);
  void getUartSleepType(UARTSleepType& result, UartStatus& status);
  void setStopBit(StopBit value, UartStatus& status);
  void getStopBit(StopBit& result, UartStatus& status);
  void setParityBit(ParityBit value, UartStatus& status);
  void getParityBit(ParityBit& result, UartStatus& status);

  // --- Link layer ----------------------------------------------------------------

  void setMinimumLinkLayerConnectionInterval(LinkLayerConnectionInterval value,
                                             UartStatus& status);
  void getMinimumLinkLayerConnectionInterval(LinkLayerConnectionInterval& result,
                                             UartStatus& status);
  void setMaximumLinkLayerConnectionInterval(LinkLayerConnectionInterval value,
                                             UartStatus& status);
  void getMaximumLinkLayerConnectionInterval(LinkLayerConnectionInterval& result,
                                             UartStatus& status);
  void setLinkLayerConnectionSlaveLatency(LayerConnectionLatency value,
                                          UartStatus& status);
  void getLinkLayerConnectionSlaveLatency(LayerConnectionLatency& result,
                                          UartStatus& status);
  void setConnectionSupervisionTimeout(ConnectionSupervisionTimeout value,
                                       UartStatus& status);
  void getConnectionSupervisionTimeout(ConnectionSupervisionTimeout& result,
                                       UartStatus& status);
  void setUpdateConnection(bool value, UartStatus& status);
  void getUpdateConnection(bool& result, UartStatus& status);

  // --- iBeacon --------------------------------------------------------------------

  void setIBeaconDeployMode(iBeaconDeployMode value, UartStatus& status);
  void setIBeaconSwitch(bool value, UartStatus& status);
  void getIBeaconSwitch(bool& result, UartStatus& status);
  void setIBeaconUUID(const iBeaconUUID& value, UartStatus& status);
  void getIBeaconUUID(iBeaconUUID& result, UartStatus& status);
  void setIBeaconMajorVersion(const VersionType& version, UartStatus& status);
  void getIBeaconMajorVersion(VersionType& version, UartStatus& status);
  void setIBeaconMinorVersion(const VersionType& version, UartStatus& status);
  void getIBeaconMinorVersion(VersionType& version, UartStatus& status);
  void setIBeaconMeasuredPower(const MeasuredPower& power, UartStatus& status);
  void getIBeaconMeasuredPower(MeasuredPower& power, UartStatus& status);

  // --- Module behaviour ------------------------------------------------------------

  void setWorkType(WorkType work, UartStatus& status);
  void getWorkType(WorkType& work, UartStatus& status);
  void setWorkMode(WorkMode mode, UartStatus& status);
  void getWorkMode(WorkMode& mode, UartStatus& status);
  void setNotifyInformation(bool notify, UartStatus& status);
  void getNotifyInformation(bool& notify, UartStatus& status);
  void setNotifyMode(NotifyMode mode, UartStatus& status);
  void getNotifyMode(NotifyMode& mode, UartStatus& status);
  void setModuleName(std::string_view name, UartStatus& status);
  std::string getModuleName(UartStatus& status);
  void setOutputPower(OutputPower power, UartStatus& status);
  void getOutputPower(OutputPower& power, UartStatus& status);
  void setModulePower(ModulePower power, UartStatus& status);
  void getModulePower(ModulePower& power, UartStatus& status);
  void setModuleAutoSleep(bool sleep, UartStatus& status);
  void getModuleAutoSleep(bool& sleep, UartStatus& status);
  void setModuleRxGain(RXGain gain, UartStatus& status);
  void getModuleRxGain(RXGain& gain, UartStatus& status);
  void setHumiInformationByteInAdvertising(const HumiInformation& info,
                                           UartStatus& status);
  void setTemperatureInformationByteInAdvertising(
      const AdvertisingTemperatureType& temperature, UartStatus& status);

  // --- Sensor / pins ------------------------------------------------------------

  void setSensorWorkInterval(const WorkInterval& interval, UartStatus& status);
  void getSensorWorkInterval(WorkInterval& interval, UartStatus& status);
  void setSensorType(SensorType value, UartStatus& status);
  void getSensorType(SensorType& result, UartStatus& status);
  void getSensorTemperatureAndHumidity(unsigned& temperature, unsigned& humidity,
                                       UartStatus& status);
  void getModuleTemperature(InternalTemperatureType& temperature, UartStatus& status);
  void setShowDeviceInformationWhenDiscovery(ShowDeviceInformation show,
                                             UartStatus& status);
  void getShowDeviceInformationWhenDiscovery(ShowDeviceInformation& show,
                                             UartStatus& status);
  void setDiscoveryTime(std::uint8_t time, UartStatus& status);
  void getDiscoveryTime(std::uint8_t& time, UartStatus& status);

  void setPIOOutputStatus(PIONumber pio, PIOOutput output, UartStatus& status);
  void getPIOOutputStatus(PIONumber pio, PIOOutput& output, UartStatus& status);
  void getPIOsOutputStatus(PIONumbers& pios, UartStatus& status);
  void setPIOsOutputStatus(const PIONumbers& pios, UartStatus& status);
  void setPIOCollectionRate(PIOCollectionRate rate, UartStatus& status);
  void getPIOCollectionRate(PIOCollectionRate& rate, UartStatus& status);
  void setPowerPinOutput(const PIONumbers& value, UartStatus& status);
  void getPowerPinOutput(PIONumbers& result, UartStatus& status);
  void setConnectPinOutput(const PIONumbers& value, UartStatus& status);
  void getConnectPinOutput(PIONumbers& result, UartStatus& status);

  void setPinCode(const PINType& pin, UartStatus& status);
  void getPinCode(PINType& pin, UartStatus& status);
  void setBondMode(BondMode mode, UartStatus& status);
  void getBondMode(BondMode& mode, UartStatus& status);
  void setSaveConnectedMAC(bool save, UartStatus& status);
  void getSaveConnectedMAC(bool& save, UartStatus& status);
  void setConnectRemoteDeviceTimeout(const ConnectTimeout& timeout,
                                     UartStatus& status);
  void getConnectRemoteDeviceTimeout(ConnectTimeout& timeout, UartStatus& status);

  // --- GATT-ish simple commands ---------------------------------------------------

  void setServiceUUID(const UUID& value, UartStatus& status);
  void getServiceUUID(UUID& result, UartStatus& status);
  void setCharacteristic(const CharacteristicType& value, UartStatus& status);
  void getCharacteristic(CharacteristicType& result, UartStatus& status);
  void setUseCharacteristicUUIDCount(CharacteristicUUIDCount count,
                                     UartStatus& status);


  // --- Streaming (As_Stream) operations ---------------------------------------
  // These mirror the Ada Scan / Scan_iBeacon / Find_*_UUID family. They drive
  // the receive handler in stream mode and drain bytes through the circular
  // response buffer, driven by the injected LastReadPositionHandler.

  void scan(const DiscoveredCallback& callback, std::uint32_t timeoutMs,
            UartStatus& status);
  void scanIBeacon(const DiscoveredIBeaconCallback& callback,
                   std::uint32_t timeoutMs, UartStatus& status);
  void findAllServicesUUID(const ServiceUUIDCallback& callback,
                           std::uint32_t timeoutMs, UartStatus& status);
  void findAllCharacteristicUUID(const CharacteristicUUIDCallback& callback,
                                 std::uint32_t timeoutMs, UartStatus& status);
  void findCharacteristicUUID(const HandleType& from, const HandleType& to,
                              const CharacteristicUUIDCallback& callback,
                              std::uint32_t timeoutMs, UartStatus& status);
  // Stream the "READ_UUID"-style dump emitted after the Find_* commands: a
  // 56-byte '*' header, CRLF-separated fixed-size records, then a second
  // header. Callbacks fire per record.
  void readCharacteristicUUID(const CharacteristicUUIDCallback& callback,
                              std::uint32_t timeoutMs, UartStatus& status);

  // --- Notification / data path (non-streaming) --------------------------------

  void enableCharacteristicNotify(const HandleType& handle, UartStatus& status,
                                  NotifyResponse& response);
  void disableCharacteristicNotify(const HandleType& handle, UartStatus& status,
                                   NotifyResponse& response);
  void readCharacteristicNotify(const HandleType& handle, UartStatus& status,
                                NotifyResponse& response);
  void readCharacteristicNotifyResponse(UartStatus& status, NotifyResponse& response);
  void setMethodAndCharacteristicHandle(const HandleType& handle, SendDataMethod method,
                                        UartStatus& status);
  void sendDataToCharacteristic(const HandleType& handle, SendDataCharacteristic method,
                                std::span<const std::uint8_t> data, UartStatus& status);

 private:
  // Shared driver for the streaming parsers. `step` returns false to stop.
  void streamLoop(const std::function<bool(std::size_t zero, std::size_t length)>& step,
                  std::size_t& pos, bool& streamClosed);
  // Drain the stream with a blocking (non-stream) receive, mirroring the Ada
  // "Stop stream" receive after the main loop.
  void drainStream(std::uint32_t timeoutMs, UartStatus& status);
  // Shared implementation for the Find_*_UUID stream parsers.
  void streamUuidRecords(const std::function<void(std::string_view)>& callback,
                         std::size_t recordLength, std::uint32_t timeoutMs,
                         UartStatus& status);
  // Receive through the configured receive handler.
  UartStatus receiveInto(std::uint8_t* data, std::size_t length,
                         std::uint32_t timeoutMs, bool asStream,
                         UartStatus& status);
  // True when byte at `offset` in the buffer is '1'.
  bool readBoolAt(std::size_t offset) const;
  // Ada decode for switches whose "true" is any byte other than '0'.
  bool readBoolNonZeroAt(std::size_t offset) const;
  // Copy `length` bytes starting at `offset` of the buffer into a std::string.
  std::string bufferString(std::size_t offset, std::size_t length) const;
  // Bytes of a fixed-size char array view.
  template <std::size_t N>
  static std::string view(const BoundedString<N>& v) {
    return std::string(v.begin(), v.end());
  }

  IUartPort& port_;
  ReceiveHandler receive_;
  LastReadPositionHandler lastReadPosition_;
  ResponseBuffer buffer_;
};

}  // namespace hm11

#endif  // HM11_DRIVER_HPP
