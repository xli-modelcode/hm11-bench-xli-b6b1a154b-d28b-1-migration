// Enum <-> wire mapping tests and helper tests.
#include "hm11/driver.hpp"
#include "hm11/protocol.hpp"

#include "test_harness.hpp"

using namespace hm11;

HMT_TEST(advertising_interval_roundtrip) {
  const char expected[] = {'0','1','2','3','4','5','6','7',
                           '8','9','A','B','C','D','E','F'};
  for (int i = 0; i < 16; ++i) {
    const auto v = static_cast<AdvertisingInterval>(i);
    HMT_CHECK_EQ(toWire(v), expected[i]);
    AdvertisingInterval back{};
    HMT_CHECK(fromWire(expected[i], back));
    HMT_CHECK_EQ(static_cast<int>(back), i);
  }
  AdvertisingInterval bad{};
  HMT_CHECK(!fromWire('G', bad));
}

HMT_TEST(advertising_type_roundtrip) {
  const char expected[] = {'0', '1', '2', '3'};
  for (int i = 0; i < 4; ++i) {
    const auto v = static_cast<AdvertisingType>(i);
    HMT_CHECK_EQ(toWire(v), expected[i]);
    AdvertisingType back{};
    HMT_CHECK(fromWire(expected[i], back));
    HMT_CHECK_EQ(static_cast<int>(back), i);
  }
}

HMT_TEST(advertising_mode_roundtrip) {
  HMT_CHECK_EQ(toWire(AdvertisingMode::Normal_Advertising), '0');
  HMT_CHECK_EQ(toWire(AdvertisingMode::Reliable_Advertising), '1');
  AdvertisingMode v{};
  HMT_CHECK(fromWire('1', v));
  HMT_CHECK_EQ(static_cast<int>(v), 1);
  HMT_CHECK(!fromWire('2', v));
}

HMT_TEST(uart_baud_rate_roundtrip) {
  const char expected[] = {'0', '1', '2', '3', '4', '5', '6', '7', '8'};
  const UARTBaudRate order[] = {UARTBaudRate::BR_9600, UARTBaudRate::BR_19200,
                                UARTBaudRate::BR_38400, UARTBaudRate::BR_57600,
                                UARTBaudRate::BR_115200, UARTBaudRate::BR_4800,
                                UARTBaudRate::BR_2400,  UARTBaudRate::BR_1200,
                                UARTBaudRate::BR_230400};
  for (int i = 0; i < 9; ++i) {
    HMT_CHECK_EQ(toWire(order[i]), expected[i]);
    UARTBaudRate back{};
    HMT_CHECK(fromWire(expected[i], back));
    HMT_CHECK_EQ(static_cast<int>(back), i);
  }
}

HMT_TEST(link_layer_connection_interval_roundtrip) {
  for (int i = 0; i < 10; ++i) {
    const auto v = static_cast<LinkLayerConnectionInterval>(i);
    const char c = static_cast<char>('0' + i);
    HMT_CHECK_EQ(toWire(v), c);
    LinkLayerConnectionInterval back{};
    HMT_CHECK(fromWire(c, back));
    HMT_CHECK_EQ(static_cast<int>(back), i);
  }
}

HMT_TEST(connection_supervision_timeout_roundtrip) {
  for (int i = 0; i < 7; ++i) {
    const auto v = static_cast<ConnectionSupervisionTimeout>(i);
    const char c = static_cast<char>('0' + i);
    HMT_CHECK_EQ(toWire(v), c);
    ConnectionSupervisionTimeout back{};
    HMT_CHECK(fromWire(c, back));
    HMT_CHECK_EQ(static_cast<int>(back), i);
  }
}

HMT_TEST(work_mode_roundtrip) {
  HMT_CHECK_EQ(toWire(WorkMode::Transmission_Mode), '0');
  HMT_CHECK_EQ(toWire(WorkMode::PIO_Collection_Mode), '1');
  HMT_CHECK_EQ(toWire(WorkMode::Remote_Control_Mode), '2');
  WorkMode v{};
  HMT_CHECK(fromWire('2', v));
  HMT_CHECK_EQ(static_cast<int>(v), 2);
  HMT_CHECK(!fromWire('3', v));
}

HMT_TEST(work_type_notify_mode_roundtrip) {
  HMT_CHECK_EQ(toWire(WorkType::Start_Immediately), '0');
  HMT_CHECK_EQ(toWire(WorkType::Respond_AT_Command), '1');
  HMT_CHECK_EQ(toWire(NotifyMode::Without_Address), '0');
  HMT_CHECK_EQ(toWire(NotifyMode::With_Address), '1');
  HMT_CHECK_EQ(toWire(OutputPower::Normal_Power), '0');
  HMT_CHECK_EQ(toWire(OutputPower::Max_Power), '1');
  HMT_CHECK_EQ(toWire(ParityBit::None), '0');
  HMT_CHECK_EQ(toWire(ParityBit::Odd), '1');
  HMT_CHECK_EQ(toWire(ParityBit::Even), '2');
  HMT_CHECK_EQ(toWire(BondMode::Not_Need_PIN), '0');
  HMT_CHECK_EQ(toWire(BondMode::Auth_Not_Need_PIN), '1');
  HMT_CHECK_EQ(toWire(BondMode::Auth_With_PIN), '2');
  HMT_CHECK_EQ(toWire(BondMode::Auth_And_Bonded), '3');
}

HMT_TEST(module_power_roundtrip) {
  const char expected[] = {'0', '1', '2', '3'};
  for (int i = 0; i < 4; ++i) {
    const auto v = static_cast<ModulePower>(i);
    HMT_CHECK_EQ(toWire(v), expected[i]);
    ModulePower back{};
    HMT_CHECK(fromWire(expected[i], back));
    HMT_CHECK_EQ(static_cast<int>(back), i);
  }
}

HMT_TEST(sensor_and_show_roundtrip) {
  HMT_CHECK_EQ(toWire(SensorType::None), '0');
  HMT_CHECK_EQ(toWire(SensorType::DHT11), '1');
  HMT_CHECK_EQ(toWire(SensorType::DS18B20), '2');
  HMT_CHECK_EQ(toWire(ShowDeviceInformation::Dont_Show), '0');
  HMT_CHECK_EQ(toWire(ShowDeviceInformation::Show_Name), '1');
  HMT_CHECK_EQ(toWire(ShowDeviceInformation::Show_RSSI), '2');
  HMT_CHECK_EQ(toWire(ShowDeviceInformation::Show_RSSI_And_Name), '3');
  HMT_CHECK_EQ(toWire(StopBit::One_Stop_Bit), '0');
  HMT_CHECK_EQ(toWire(StopBit::Two_Stop_Bit), '1');
  HMT_CHECK_EQ(toWire(UARTSleepType::Can_Wake_Up_Through_UART), '0');
  HMT_CHECK_EQ(toWire(UARTSleepType::Shutdown_UART), '1');
  HMT_CHECK_EQ(toWire(RXGain::No), '0');
  HMT_CHECK_EQ(toWire(RXGain::Open), '1');
  HMT_CHECK_EQ(toWire(Role::Peripheral), '0');
  HMT_CHECK_EQ(toWire(Role::Central), '1');
}

HMT_TEST(mac_address_type_wire_codes) {
  HMT_CHECK_EQ(toWire(MACAddressType::Normal_Address), 'N');
  HMT_CHECK_EQ(toWire(MACAddressType::Static_MAC), '0');
  HMT_CHECK_EQ(toWire(MACAddressType::Static_Random_MAC), '1');
  HMT_CHECK_EQ(toWire(MACAddressType::Random_MAC), '2');
  MACAddressType v{};
  HMT_CHECK(fromWire('N', v));
  HMT_CHECK_EQ(static_cast<int>(v), static_cast<int>(MACAddressType::Normal_Address));
}

HMT_TEST(bool_wire_roundtrip) {
  HMT_CHECK_EQ(boolToWire(true), '1');
  HMT_CHECK_EQ(boolToWire(false), '0');
}

HMT_TEST(send_data_method_codes) {
  HMT_CHECK(sendDataMethodToWire(SendDataMethod::Write) == "WR");
  HMT_CHECK(sendDataMethodToWire(SendDataMethod::Write_Without_Response) == "WN");
  HMT_CHECK(sendDataMethodToWire(SendDataMethod::Indicate) == "IN");
  HMT_CHECK(sendDataMethodToWire(SendDataMethod::Notify) == "NO");
  HMT_CHECK(sendDataCharacteristicToWire(SendDataCharacteristic::Write) == "WR");
  HMT_CHECK(sendDataCharacteristicToWire(SendDataCharacteristic::Write_Without_Response) == "WN");
}

HMT_TEST(connect_result_wire) {
  HMT_CHECK(connectResultFromWire('L') == ConnectResult::Connecting);
  HMT_CHECK(connectResultFromWire('E') == ConnectResult::Connect_Error);
  HMT_CHECK(connectResultFromWire('F') == ConnectResult::Connect_Fail);
  HMT_CHECK(connectResultFromWire('N') == ConnectResult::No_Address);
  HMT_CHECK(connectResultFromWire('0') == ConnectResult::Connected);
  HMT_CHECK(connectResultFromWire('5') == ConnectResult::Connected);
  HMT_CHECK(connectResultFromWire(' ') == ConnectResult::Connected);
  HMT_CHECK(connectResultFromWire('\0') == ConnectResult::Connected);
  HMT_CHECK(connectResultFromWire('X') == ConnectResult::Other_Error);
}

HMT_TEST(parse_unsigned_basic) {
  const std::uint8_t digits[] = {'1', '2', '3'};
  unsigned long v = 0;
  HMT_CHECK(parseUnsigned(digits, sizeof(digits), v));
  HMT_CHECK_EQ(v, 123ul);
  const std::uint8_t bad[] = {'1', 'a'};
  HMT_CHECK(!parseUnsigned(bad, sizeof(bad), v));
  HMT_CHECK(!parseUnsigned(digits, 0, v));
}


HMT_TEST(pio_output_wire_codes) {
  HMT_CHECK_EQ(toWire(PIOOutput::Low), '0');
  HMT_CHECK_EQ(toWire(PIOOutput::High), '1');
  PIOOutput v{};
  HMT_CHECK(fromWire('0', v) && v == PIOOutput::Low);
  HMT_CHECK(fromWire('1', v) && v == PIOOutput::High);
  HMT_CHECK(!fromWire('x', v));
}

HMT_TEST(ibeacon_deploy_mode_wire_codes) {
  // Ada sends "AT+DELO" + (pos + 1) as the deploy-mode byte; pos(Broadcast_Scanning)=0 -> '1',
  // pos(Only_Broadcast)=1 -> '2'. Decode must round-trip.
  HMT_CHECK_EQ(static_cast<int>(iBeaconDeployMode::Broadcast_Scanning), 0);
  HMT_CHECK_EQ(static_cast<int>(iBeaconDeployMode::Only_Broadcast), 1);
}

HMT_TEST(protocol_constants_byte_exact) {
  // OK+ / AT+ prefixes used across the driver.
  HMT_CHECK(std::string(OkGet) == "OK+Get:");
  HMT_CHECK(std::string(OkSet) == "OK+Set:");
  HMT_CHECK(std::string(OkConn) == "OK+CONN");
  HMT_CHECK(std::string(OkLost) == "OK+LOST");
  HMT_CHECK(std::string(OkDiscs) == "OK+DISCS");
  HMT_CHECK(std::string(OkDisc) == "OK+DISC:");
  HMT_CHECK(std::string(OkIBeacon) == "OK+DISC");
  HMT_CHECK(std::string(OkName) == "OK+NAME:");
  HMT_CHECK(std::string(OkRssi) == "OK+RSSI:");
  HMT_CHECK(std::string(OkDiscEnd) == "OK+DISCE");
  HMT_CHECK(std::string(OkSendOk) == "OK+SEND-OK");
  HMT_CHECK(std::string(OkDataEr) == "OK+DATA-ER");
  HMT_CHECK(std::string(WhenConnectedMessage) == "OK+CONN");
  HMT_CHECK(std::string(WhenDisconnectedMessage) == "OK+LOST");
}

HMT_MAIN()
