// Plumbing tests against a scripted fake UART.
#include "hm11/driver.hpp"

#include "fake_uart.hpp"
#include "test_harness.hpp"

#include <cstring>
#include <string>
#include <vector>

using namespace hm11;
using hm11test::FakeUartPort;

namespace {
struct Fixture {
  FakeUartPort port;
  Hm11Driver driver{port};
};
}  // namespace

HMT_TEST(transmit_writes_exact_bytes) {
  Fixture f;
  UartStatus st = f.driver.transmit("AT+ROLE?");
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+ROLE?");
}

HMT_TEST(transmit_with_payload_concatenates) {
  Fixture f;
  const std::uint8_t payload[] = {0x01, 0x02, 0xFF};
  UartStatus st = f.driver.transmit("AT+SEND_DATAWR0001",
                                    std::span<const std::uint8_t>(payload, 3));
  HMT_CHECK(st == UartStatus::Ok);
  const std::vector<std::uint8_t> expect = {'A','T','+','S','E','N','D','_','D','A','T','A',
                                           'W','R','0','0','0','1', 0x01, 0x02, 0xFF};
  HMT_CHECK(f.port.transmitted == expect);
}

HMT_TEST(transmit_reports_uart_error) {
  Fixture f;
  f.port.transmitStatus = UartStatus::Err_Error;
  UartStatus st = f.driver.transmit("AT");
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(check_response_ok_and_mismatch) {
  const std::uint8_t buf[] = {'O', 'K', '+', 'S', 'e', 't', ':', '1'};
  UartStatus st = UartStatus::Ok;
  Hm11Driver::checkResponse(buf, sizeof(buf), "OK+Set:", st);
  HMT_CHECK(st == UartStatus::Ok);

  st = UartStatus::Ok;
  Hm11Driver::checkResponse(buf, sizeof(buf), "OK+Get:", st);
  HMT_CHECK(st == UartStatus::Err_Error);

  // Short buffer -> error even if prefix matches partially.
  st = UartStatus::Ok;
  Hm11Driver::checkResponse(buf, 3, "OK+Set:", st);
  HMT_CHECK(st == UartStatus::Err_Error);

  // Existing error is preserved.
  st = UartStatus::Err_Timeout;
  Hm11Driver::checkResponse(buf, sizeof(buf), "OK+Set:", st);
  HMT_CHECK(st == UartStatus::Err_Timeout);
}

HMT_TEST(transmit_and_check_happy_path) {
  Fixture f;
  f.port.queueResponse("OK+Set:1");
  UartStatus st{};
  f.driver.transmitAndCheck("AT+ROLE1", "OK+Set:", std::string_view("OK+Set:").size() + 1, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+ROLE1");
  HMT_CHECK_EQ(f.driver.buffer().at(7), '1');
}

HMT_TEST(transmit_and_check_bad_response_sets_error) {
  Fixture f;
  f.port.queueResponse("OK+Set:1");
  UartStatus st{};
  f.driver.transmitAndCheck("AT+ROLE1", "OK+Get:", 7, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(transmit_and_check_skips_receive_when_transmit_fails) {
  Fixture f;
  f.port.transmitStatus = UartStatus::Err_Error;
  UartStatus st{};
  f.driver.transmitAndCheck("AT", "OK", st);
  HMT_CHECK(st == UartStatus::Err_Error);
  HMT_CHECK(f.port.rxChunks.empty());
}

HMT_TEST(default_receive_handler_fills_buffer_and_zeroes_it) {
  FakeUartPort port;
  std::vector<std::uint8_t> buf(4, 0xAA);
  port.queueResponse(std::string("AB"));
  UartStatus st = defaultReceiveHandler(port, buf.data(), buf.size(), 1000, false);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(buf[0], 'A');
  HMT_CHECK_EQ(buf[1], 'B');
  HMT_CHECK_EQ(buf[2], 0);
  HMT_CHECK_EQ(buf[3], 0);
}

HMT_TEST(default_receive_handler_rejects_null_buffer) {
  FakeUartPort port;
  UartStatus st = defaultReceiveHandler(port, nullptr, 8, 1000, false);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(test_command_sends_at_and_expects_ok) {
  Fixture f;
  f.port.queueResponse("OK");
  UartStatus st{};
  f.driver.test(st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT");
}

HMT_TEST(test_command_bad_response) {
  Fixture f;
  f.port.queueResponse("NO");
  UartStatus st{};
  f.driver.test(st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(wake_up_sends_seven_W) {
  Fixture f;
  f.port.queueResponse("OK+WAKE");
  UartStatus st{};
  f.driver.wakeUp(st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "WWWWWWW");
}

HMT_TEST(sleep_sends_sleep_and_expects_ok_sleep) {
  Fixture f;
  f.port.queueResponse("OK+SLEEP");
  UartStatus st{};
  f.driver.sleep(st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+SLEEP");
}

HMT_TEST(software_version_reads_until_zero) {
  Fixture f;
  std::string reply("HMSoft V700", 12);
  reply.push_back('\0');
  f.port.queueResponse(reply);
  UartStatus st{};
  const std::string v = f.driver.softwareVersion(st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(v == "HMSoft V700");
}

HMT_TEST(get_role_parses_ok_get) {
  Fixture f;
  f.port.queueResponse("OK+Get:1");
  Role role = Role::Peripheral;
  UartStatus st{};
  f.driver.getRole(role, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(role == Role::Central);
  HMT_CHECK(f.port.transmittedString() == "AT+ROLE?");
}

HMT_TEST(get_role_rejects_invalid_digit) {
  Fixture f;
  f.port.queueResponse("OK+Get:9");
  Role role = Role::Peripheral;
  UartStatus st{};
  f.driver.getRole(role, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(set_role_sends_expected_bytes) {
  Fixture f;
  f.port.queueResponse("OK+Set:1");
  UartStatus st{};
  f.driver.setRole(Role::Central, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+ROLE1");
}

HMT_TEST(get_mac_address_reads_12_bytes) {
  Fixture f;
  f.port.queueResponse(std::string("OK+ADDR:") + "B4994C010203");
  MACAddress mac{};
  UartStatus st{};
  f.driver.getMacAddress(mac, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(std::string(mac.begin(), mac.end()) == "B4994C010203");
  HMT_CHECK(f.port.transmittedString() == "AT+ADDR?");
}

HMT_TEST(set_battery_information_sends_percent) {
  Fixture f;
  f.port.queueResponse("OK+BATT100");
  UartStatus st{};
  f.driver.setBatteryInformation(100, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+BATT100");
}

HMT_TEST(query_battery_information_parses_number) {
  Fixture f;
  std::string reply = "OK+Get:87";
  reply.push_back('\0');
  f.port.queueResponse(reply);
  unsigned pct = 0;
  UartStatus st{};
  f.driver.queryBatteryInformation(pct, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(pct, 87u);
}

HMT_TEST(connect_sends_mac_address_type_prefix) {
  Fixture f;
  f.port.queueResponse(std::string("OK+CON") + "NN" + "\0", hm11::UartStatus::Ok);
  // Ada expects Expect = "OK+CO" & T & T, i.e. "OK+CONN" for Normal_Address? No:
  // Expect is "OK+CO" + T + T = "OK+CONN" only when T == 'N'. Use exact bytes.
  MACAddress mac{};
  const char* m = "B4994C010203";
  std::memcpy(mac.data(), m, 12);
  ConnectResult result = ConnectResult::Other_Error;
  UartStatus st{};
  f.driver.connect(MACAddressType::Normal_Address, mac, result, st);
  HMT_CHECK(f.port.transmittedString() == "AT+CONB4994C010203");
}

HMT_TEST(connect_by_index_sends_index) {
  Fixture f;
  f.port.queueResponse(std::string("OK+CONN") + "\0");
  ConnectResult result = ConnectResult::Other_Error;
  UartStatus st{};
  f.driver.connect(3, result, st);
  HMT_CHECK(f.port.transmittedString() == "AT+CONN3");
}

HMT_TEST(set_uart_baud_rate_uses_wire_code) {
  Fixture f;
  f.port.queueResponse("OK+Set:4");
  UartStatus st{};
  f.driver.setUartBaudRate(UARTBaudRate::BR_115200, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+BAUD4");
}

HMT_TEST(get_uart_baud_rate_parses_wire_code) {
  Fixture f;
  f.port.queueResponse("OK+Get:8");
  UARTBaudRate rate{};
  UartStatus st{};
  f.driver.getUartBaudRate(rate, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(rate == UARTBaudRate::BR_230400);
}

HMT_TEST(set_module_auto_sleep_inverts_value) {
  Fixture f;
  f.port.queueResponse("OK+Set:1");
  UartStatus st{};
  f.driver.setModuleAutoSleep(false, st);
  HMT_CHECK(f.port.transmittedString() == "AT+PWRM1");
}

HMT_TEST(get_module_auto_sleep_inverts_value) {
  Fixture f;
  f.port.queueResponse("OK+Get:0");
  bool sleep = false;
  UartStatus st{};
  f.driver.getModuleAutoSleep(sleep, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(sleep == true);
}

HMT_TEST(set_save_connected_mac_inverts_value) {
  Fixture f;
  f.port.queueResponse("OK+Set:1");
  UartStatus st{};
  f.driver.setSaveConnectedMAC(false, st);
  HMT_CHECK(f.port.transmittedString() == "AT+SAVE1");
}

HMT_TEST(receive_failure_surfaces_as_status) {
  Fixture f;
  f.port.queueResponse("OK+Get:0", UartStatus::Err_Timeout);
  UartStatus st{};
  Role role{};
  f.driver.getRole(role, st);
  HMT_CHECK(st == UartStatus::Err_Timeout);
}

HMT_TEST(set_module_name_sends_expected_bytes) {
  Fixture f;
  f.port.queueResponse(std::string("OK+Set:HMSoft"));
  UartStatus st{};
  f.driver.setModuleName("HMSoft", st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+NAMEHMSoft");
}

HMT_TEST(get_module_name_stops_at_zero) {
  Fixture f;
  std::string reply = std::string("OK+NAME:") + "MyDev";
  reply.push_back('\0');
  f.port.queueResponse(reply);
  UartStatus st{};
  const std::string name = f.driver.getModuleName(st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(name == "MyDev");
}

HMT_TEST(set_ibeacon_uuid_sends_four_chunks) {
  Fixture f;
  const char* u = "0123456789ABCDEF0123456789ABCDEF";
  for (int i = 0; i < 4; ++i) {
    const std::string chunk(u + i * 8, 8);
    f.port.queueResponse(std::string("OK+Set:") + std::to_string(i) + "0x" + chunk);
  }
  iBeaconUUID uuid{};
  std::memcpy(uuid.data(), u, 32);
  UartStatus st{};
  f.driver.setIBeaconUUID(uuid, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() ==
            "AT+IBE00x01234567" "AT+IBE10x89ABCDEF"
            "AT+IBE20x01234567" "AT+IBE30x89ABCDEF");
}

HMT_TEST(pio_pio1_special_case_command) {
  Fixture f;
  f.port.queueResponse("OK+Set:1");
  UartStatus st{};
  f.driver.setPIOOutputStatus(1, PIOOutput::High, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+PIO11");
}

HMT_TEST(pio_other_uses_colon_expect) {
  Fixture f;
  f.port.queueResponse("OK+PIO2:1");
  UartStatus st{};
  f.driver.setPIOOutputStatus(2, PIOOutput::High, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+PIO21");
}

HMT_TEST(pio_output_status_read_pio1) {
  Fixture f;
  f.port.queueResponse("OK+Get:1");
  PIOOutput out = PIOOutput::Low;
  UartStatus st{};
  f.driver.getPIOOutputStatus(1, out, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(out == PIOOutput::High);
}

HMT_TEST(pio_output_status_read_other) {
  Fixture f;
  f.port.queueResponse("OK+PIO2:0");
  PIOOutput out = PIOOutput::High;
  UartStatus st{};
  f.driver.getPIOOutputStatus(2, out, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(out == PIOOutput::Low);
}

HMT_TEST(sensor_work_interval_single_digit_uses_short_command) {
  Fixture f;
  f.port.queueResponse("OK+Set:5");
  UartStatus st{};
  WorkInterval v{'0', '5'};
  f.driver.setSensorWorkInterval(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+RAT5");
}

HMT_TEST(sensor_work_interval_two_digits) {
  Fixture f;
  f.port.queueResponse("OK+Set:12");
  UartStatus st{};
  WorkInterval v{'1', '2'};
  f.driver.setSensorWorkInterval(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+RAT12");
}

HMT_TEST(get_bond_mode_reads_show_command) {
  Fixture f;
  f.port.queueResponse("OK+Get:2");
  BondMode mode{};
  UartStatus st{};
  f.driver.getBondMode(mode, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(mode == BondMode::Auth_With_PIN);
  HMT_CHECK(f.port.transmittedString() == "AT+SHOW?");
}

HMT_TEST(set_bond_mode_sends_type) {
  Fixture f;
  f.port.queueResponse("OK+Set:3");
  UartStatus st{};
  f.driver.setBondMode(BondMode::Auth_And_Bonded, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+TYPE3");
}


HMT_TEST(enable_notify_sends_handle_and_reads_ok) {
  Fixture f;
  f.port.queueResponse("OK+SEND-OK");
  HandleType h{};
  const char* s = "0012";
  std::memcpy(h.data(), s, 4);
  UartStatus st{};
  NotifyResponse resp = NotifyResponse::Send_Er;
  f.driver.enableCharacteristicNotify(h, st, resp);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(resp == NotifyResponse::Send_Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+NOTIFY_ON0012");
}

HMT_TEST(read_notify_reports_data_error) {
  Fixture f;
  f.port.queueResponse("OK+DATA-ER");
  HandleType h{};
  const char* s = "00AB";
  std::memcpy(h.data(), s, 4);
  UartStatus st{};
  NotifyResponse resp = NotifyResponse::Send_Ok;
  f.driver.readCharacteristicNotify(h, st, resp);
  HMT_CHECK(resp == NotifyResponse::Data_Er);
  HMT_CHECK(f.port.transmittedString() == "AT+READDATA00AB");
}

HMT_TEST(set_method_and_handle_sends_method_and_handle) {
  Fixture f;
  f.port.queueResponse("OK+SEND-OK");
  HandleType h{};
  const char* s = "01FF";
  std::memcpy(h.data(), s, 4);
  UartStatus st{};
  f.driver.setMethodAndCharacteristicHandle(h, SendDataMethod::Write_Without_Response, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+SET_WAYWN01FF");
}

HMT_TEST(send_data_to_characteristic_appends_payload) {
  Fixture f;
  HandleType h{};
  const char* s = "00A0";
  std::memcpy(h.data(), s, 4);
  const std::uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};
  UartStatus st{};
  f.driver.sendDataToCharacteristic(h, SendDataCharacteristic::Write,
                                    std::span<const std::uint8_t>(payload, 4), st);
  HMT_CHECK(st == UartStatus::Ok);
  const std::string expected = std::string("AT+SEND_DATAWR00A0", 18) +
                               std::string(reinterpret_cast<const char*>(payload), 4);
  HMT_CHECK(f.port.transmittedString() == expected);
}


HMT_TEST(ibeacon_deploy_mode_sends_delo_plus_pos_plus_one) {
  for (int value = 0; value <= 1; ++value) {
    Fixture f;
    const char expected[] = {static_cast<char>('1' + value), '\0'};
    f.port.queueResponse(std::string("OK+DELO") + expected);
    UartStatus st{};
    f.driver.setIBeaconDeployMode(static_cast<iBeaconDeployMode>(value), st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(f.port.transmittedString() == std::string("AT+DELO") + expected);
  }
}

HMT_TEST(reset_restart_start_clear_erase_bytes) {
  struct Case { void (Hm11Driver::*fn)(UartStatus&); const char* cmd; const char* resp; };
  const Case cases[] = {
    {&Hm11Driver::reset, "AT+RENEW", "OK+RENEW"},
    {&Hm11Driver::restart, "AT+RESET", "OK+RESET"},
    {&Hm11Driver::startWorking, "AT+START", "OK+START"},
    {&Hm11Driver::clearLastConnectedAddress, "AT+CLEAR", "OK+CLEAR"},
    {&Hm11Driver::removeBondInformation, "AT+ERASE", "OK+ERASE"},
  };
  for (const auto& c : cases) {
    Fixture f;
    f.port.queueResponse(c.resp);
    UartStatus st{};
    (f.driver.*c.fn)(st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(f.port.transmittedString() == c.cmd);
  }
}

HMT_TEST(disconnect_expects_ok_lost) {
  Fixture f;
  f.port.queueResponse("OK+LOST");
  UartStatus st{};
  f.driver.disconnect(st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT");
}

HMT_TEST(when_connected_and_disconnected_message_constants) {
  HMT_CHECK(std::string(WhenConnectedMessage) == "OK+CONN");
  HMT_CHECK(std::string(WhenDisconnectedMessage) == "OK+LOST");
}


// --- Extended coverage: byte-exact set/get for the remaining simple commands ---

namespace {

template <typename Enum>
void enum_set_get_roundtrip(void (Hm11Driver::*setter)(Enum, UartStatus&),
                            void (Hm11Driver::*getter)(Enum&, UartStatus&),
                            Enum value, char wire, const char* set_cmd,
                            const char* get_cmd) {
  {
    Fixture f;
    f.port.queueResponse(std::string("OK+Set:") + wire);
    UartStatus st{};
    (f.driver.*setter)(value, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(f.port.transmittedString() == std::string(set_cmd) + wire);
  }
  {
    Fixture f;
    f.port.queueResponse(std::string("OK+Get:") + wire);
    Enum out{};
    UartStatus st{};
    (f.driver.*getter)(out, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(out == value);
    HMT_CHECK(f.port.transmittedString() == get_cmd);
  }
  {
    Fixture f;
    f.port.queueResponse("OK+Get:Z");
    Enum out{};
    UartStatus st{};
    (f.driver.*getter)(out, st);
    HMT_CHECK(st == UartStatus::Err_Error);
  }
}

void bool_set_get_roundtrip(void (Hm11Driver::*setter)(bool, UartStatus&),
                            void (Hm11Driver::*getter)(bool&, UartStatus&),
                            const char* set_cmd, const char* get_cmd,
                            bool set_inverted = false, bool get_inverted = false) {
  const char set_wire = set_inverted ? '1' : '0';
  {
    Fixture f;
    f.port.queueResponse(std::string("OK+Set:") + set_wire);
    UartStatus st{};
    (f.driver.*setter)(false, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(f.port.transmittedString() == std::string(set_cmd) + set_wire);
  }
  {
    Fixture f;
    const char get_wire = get_inverted ? '0' : '1';
    f.port.queueResponse(std::string("OK+Get:") + get_wire);
    bool out = false;
    UartStatus st{};
    (f.driver.*getter)(out, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(out == true);
    HMT_CHECK(f.port.transmittedString() == get_cmd);
  }
}

}  // namespace

HMT_TEST(advertising_interval_roundtrip) {
  enum_set_get_roundtrip<AdvertisingInterval>(&Hm11Driver::setAdvertisingInterval,
                                              &Hm11Driver::getAdvertisingInterval,
                                              AdvertisingInterval::ms_2000, 'A',
                                              "AT+ADVI", "AT+ADVI?");
}

HMT_TEST(advertising_type_roundtrip) {
  enum_set_get_roundtrip<AdvertisingType>(&Hm11Driver::setAdvertisingType,
                                          &Hm11Driver::getAdvertisingType,
                                          AdvertisingType::Advertising_ScanResponse, '2',
                                          "AT+ADTY", "AT+ADTY?");
}

HMT_TEST(reliable_advertising_mode_roundtrip) {
  enum_set_get_roundtrip<AdvertisingMode>(&Hm11Driver::setReliableAdvertisingMode,
                                          &Hm11Driver::getReliableAdvertisingMode,
                                          AdvertisingMode::Reliable_Advertising, '1',
                                          "AT+RELI", "AT+RELI?");
}

HMT_TEST(minimum_link_layer_interval_roundtrip) {
  enum_set_get_roundtrip<LinkLayerConnectionInterval>(
      &Hm11Driver::setMinimumLinkLayerConnectionInterval,
      &Hm11Driver::getMinimumLinkLayerConnectionInterval,
      LinkLayerConnectionInterval::ms_20, '3', "AT+COMI", "AT+COMI?");
}

HMT_TEST(maximum_link_layer_interval_roundtrip) {
  enum_set_get_roundtrip<LinkLayerConnectionInterval>(
      &Hm11Driver::setMaximumLinkLayerConnectionInterval,
      &Hm11Driver::getMaximumLinkLayerConnectionInterval,
      LinkLayerConnectionInterval::ms_20, '3', "AT+COMA", "AT+COMA?");
}

HMT_TEST(connection_supervision_timeout_roundtrip) {
  enum_set_get_roundtrip<ConnectionSupervisionTimeout>(
      &Hm11Driver::setConnectionSupervisionTimeout,
      &Hm11Driver::getConnectionSupervisionTimeout,
      ConnectionSupervisionTimeout::ms_3000, '3', "AT+COSU", "AT+COSU?");
}

HMT_TEST(uart_sleep_type_roundtrip) {
  enum_set_get_roundtrip<UARTSleepType>(&Hm11Driver::setUartSleepType,
                                        &Hm11Driver::getUartSleepType,
                                        UARTSleepType::Shutdown_UART, '1', "AT+UART",
                                        "AT+UART?");
}

HMT_TEST(stop_bit_roundtrip) {
  enum_set_get_roundtrip<StopBit>(&Hm11Driver::setStopBit, &Hm11Driver::getStopBit,
                                  StopBit::Two_Stop_Bit, '1', "AT+STOP", "AT+STOP?");
}

HMT_TEST(parity_bit_roundtrip) {
  enum_set_get_roundtrip<ParityBit>(&Hm11Driver::setParityBit,
                                    &Hm11Driver::getParityBit,
                                    ParityBit::Even, '2', "AT+PARI", "AT+PARI?");
}

HMT_TEST(work_type_roundtrip) {
  enum_set_get_roundtrip<WorkType>(&Hm11Driver::setWorkType, &Hm11Driver::getWorkType,
                                   WorkType::Respond_AT_Command, '1', "AT+IMME",
                                   "AT+IMME?");
}

HMT_TEST(work_mode_roundtrip) {
  enum_set_get_roundtrip<WorkMode>(&Hm11Driver::setWorkMode, &Hm11Driver::getWorkMode,
                                   WorkMode::Remote_Control_Mode, '2', "AT+MODE",
                                   "AT+MODE?");
}

HMT_TEST(notify_mode_roundtrip) {
  enum_set_get_roundtrip<NotifyMode>(&Hm11Driver::setNotifyMode,
                                     &Hm11Driver::getNotifyMode, NotifyMode::With_Address,
                                     '1', "AT+NOTP", "AT+NOTP?");
}

HMT_TEST(output_power_roundtrip) {
  enum_set_get_roundtrip<OutputPower>(&Hm11Driver::setOutputPower,
                                      &Hm11Driver::getOutputPower,
                                      OutputPower::Max_Power, '1', "AT+PCTL", "AT+PCTL?");
}

HMT_TEST(module_power_roundtrip) {
  enum_set_get_roundtrip<ModulePower>(&Hm11Driver::setModulePower,
                                      &Hm11Driver::getModulePower, ModulePower::Dbm_6,
                                      '3', "AT+POWE", "AT+POWE?");
}

HMT_TEST(module_rx_gain_roundtrip) {
  enum_set_get_roundtrip<RXGain>(&Hm11Driver::setModuleRxGain,
                                 &Hm11Driver::getModuleRxGain, RXGain::Open, '1',
                                 "AT+GAIN", "AT+GAIN?");
}

HMT_TEST(sensor_type_roundtrip) {
  enum_set_get_roundtrip<SensorType>(&Hm11Driver::setSensorType,
                                     &Hm11Driver::getSensorType, SensorType::DS18B20, '2',
                                     "AT+SENS", "AT+SENS?");
}

HMT_TEST(show_device_information_roundtrip) {
  enum_set_get_roundtrip<ShowDeviceInformation>(
      &Hm11Driver::setShowDeviceInformationWhenDiscovery,
      &Hm11Driver::getShowDeviceInformationWhenDiscovery,
      ShowDeviceInformation::Show_RSSI_And_Name, '3', "AT+SHOW", "AT+SHOW?");
}

HMT_TEST(white_list_switch_roundtrip) {
  bool_set_get_roundtrip(&Hm11Driver::setWhiteListSwitch, &Hm11Driver::getWhiteListSwitch,
                         "AT+ALLO", "AT+ALLO?");
}

HMT_TEST(battery_monitor_switch_roundtrip) {
  bool_set_get_roundtrip(&Hm11Driver::setBatteryMonitorSwitch,
                         &Hm11Driver::getBatteryMonitorSwitch, "AT+BATC", "AT+BATC?");
}

HMT_TEST(uart_flow_control_switch_roundtrip) {
  bool_set_get_roundtrip(&Hm11Driver::setUartFlowControlSwitch,
                         &Hm11Driver::getUartFlowControlSwitch, "AT+FIOW", "AT+FIOW?");
}

HMT_TEST(update_connection_roundtrip) {
  bool_set_get_roundtrip(&Hm11Driver::setUpdateConnection,
                         &Hm11Driver::getUpdateConnection, "AT+COUP", "AT+COUP?");
}

HMT_TEST(ibeacon_switch_roundtrip) {
  bool_set_get_roundtrip(&Hm11Driver::setIBeaconSwitch, &Hm11Driver::getIBeaconSwitch,
                         "AT+IBEA", "AT+IBEA?");
}

HMT_TEST(notify_information_roundtrip) {
  bool_set_get_roundtrip(&Hm11Driver::setNotifyInformation,
                         &Hm11Driver::getNotifyInformation, "AT+NOTI", "AT+NOTI?");
}

HMT_TEST(save_connected_mac_get_inverts_value) {
  bool_set_get_roundtrip(&Hm11Driver::setSaveConnectedMAC,
                         &Hm11Driver::getSaveConnectedMAC, "AT+SAVE", "AT+SAVE?",
                         /*set_inverted=*/true, /*get_inverted=*/true);
}

HMT_TEST(set_white_list_mac_addresses_sends_index_and_mac) {
  Fixture f;
  MACAddress mac{};
  std::memcpy(mac.data(), "B4994C010203", 12);
  f.port.queueResponse(std::string("OK+Set:") + "B4994C010203");
  UartStatus st{};
  f.driver.setWhiteListMacAddresses(2, mac, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+AD2B4994C010203");
}

HMT_TEST(get_white_list_mac_address_roundtrip) {
  Fixture f;
  f.port.queueResponse(std::string("OK+AD2?:B4994C010203"));
  MACAddress mac{};
  UartStatus st{};
  f.driver.getWhiteListMacAddress(2, mac, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+AD2??");
  HMT_CHECK(std::memcmp(mac.data(), "B4994C010203", 12) == 0);
}

HMT_TEST(set_link_layer_connection_slave_latency_sends_digit) {
  Fixture f;
  f.port.queueResponse("OK+Set:3");
  UartStatus st{};
  f.driver.setLinkLayerConnectionSlaveLatency(3, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+COLA3");
}

HMT_TEST(get_link_layer_connection_slave_latency_parses_digit) {
  Fixture f;
  f.port.queueResponse("OK+Get:4");
  LayerConnectionLatency v = 0;
  UartStatus st{};
  f.driver.getLinkLayerConnectionSlaveLatency(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(v == 4);
  HMT_CHECK(f.port.transmittedString() == "AT+COLA?");
}

HMT_TEST(get_link_layer_connection_slave_latency_rejects_out_of_range) {
  Fixture f;
  f.port.queueResponse("OK+Get:9");
  LayerConnectionLatency v = 0;
  UartStatus st{};
  f.driver.getLinkLayerConnectionSlaveLatency(v, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(set_advertising_flag_sends_bytes) {
  Fixture f;
  AdvertisingFlag flag{};
  std::memcpy(flag.data(), "0A", 2);
  f.port.queueResponse("OK+Set:0A");
  UartStatus st{};
  f.driver.setAdvertisingFlag(flag, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+FLAG0A");
}

HMT_TEST(set_module_advertisement_data_sends_bytes) {
  Fixture f;
  AdvertisementData data{};
  std::memcpy(data.data(), "01020304050A", 12);
  f.port.queueResponse("OK+Set:01020304050A");
  UartStatus st{};
  f.driver.setModuleAdvertisementData(data, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+PACK01020304050A");
}

HMT_TEST(set_humi_information_byte_sends_bytes) {
  Fixture f;
  HumiInformation info{};
  std::memcpy(info.data(), "45", 2);
  f.port.queueResponse("OK+Set:45");
  UartStatus st{};
  f.driver.setHumiInformationByteInAdvertising(info, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+HUMI45");
}

HMT_TEST(set_temperature_information_byte_sends_hex_bytes) {
  Fixture f;
  AdvertisingTemperatureType temp{};
  std::memcpy(temp.data(), "7F", 2);
  f.port.queueResponse("OK+Set:0x7F");
  UartStatus st{};
  f.driver.setTemperatureInformationByteInAdvertising(temp, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+TEMP0x7F");
}

HMT_TEST(set_and_get_service_uuid_roundtrip) {
  Fixture f;
  UUID value{};
  std::memcpy(value.data(), "1A2B", 4);
  f.port.queueResponse("OK+Set:0x1A2B");
  UartStatus st{};
  f.driver.setServiceUUID(value, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+UUID0x1A2B");

  Fixture f2;
  f2.port.queueResponse("OK+Get:0x1A2B");
  UUID got{};
  UartStatus st2{};
  f2.driver.getServiceUUID(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "1A2B", 4) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+UUID?");
}

HMT_TEST(set_and_get_characteristic_roundtrip) {
  Fixture f;
  CharacteristicType value{};
  std::memcpy(value.data(), "FFE1", 4);
  f.port.queueResponse("OK+Set:0xFFE1");
  UartStatus st{};
  f.driver.setCharacteristic(value, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+CHAR0xFFE1");

  Fixture f2;
  f2.port.queueResponse("OK+Get:0xFFE1");
  CharacteristicType got{};
  UartStatus st2{};
  f2.driver.getCharacteristic(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "FFE1", 4) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+CHAR?");
}

HMT_TEST(set_use_characteristic_uuid_count_sends_expected_bytes) {
  struct Case { CharacteristicUUIDCount count; const char* cmd; const char* resp; };
  const Case cases[] = {
      {CharacteristicUUIDCount::Query, "AT+FFE2?", "OK+Set:?"},
      {CharacteristicUUIDCount::One, "AT+FFE21", "OK+Set:1"},
      {CharacteristicUUIDCount::One_And_Next, "AT+FFE22", "OK+Set:2"},
      {CharacteristicUUIDCount::One_And_Prev, "AT+FFE23", "OK+Set:3"},
  };
  for (const auto& c : cases) {
    Fixture f;
    f.port.queueResponse(c.resp);
    UartStatus st{};
    f.driver.setUseCharacteristicUUIDCount(c.count, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(f.port.transmittedString() == c.cmd);
  }
}

HMT_TEST(connect_last_device_sends_connl_and_decodes_result) {
  {
    Fixture f;
    f.port.queueResponse("OK+CONN0");
    ConnectResult result = ConnectResult::Other_Error;
    UartStatus st{};
    f.driver.connectLastDevice(result, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(result == ConnectResult::Connected);
    HMT_CHECK(f.port.transmittedString() == "AT+CONNL");
  }
  {
    Fixture f;
    f.port.queueResponse("OK+CONNL");
    ConnectResult result = ConnectResult::Other_Error;
    UartStatus st{};
    f.driver.connectLastDevice(result, st);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(result == ConnectResult::Connecting);
  }
}

HMT_TEST(get_last_connected_device_address_reads_mac) {
  Fixture f;
  f.port.queueResponse(std::string("OK+RADD:B4994C010203"));
  MACAddress mac{};
  UartStatus st{};
  f.driver.getLastConnectedDeviceAddress(mac, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(std::memcmp(mac.data(), "B4994C010203", 12) == 0);
  HMT_CHECK(f.port.transmittedString() == "AT+RADD?");
}

HMT_TEST(get_ibeacon_uuid_reads_four_chunks) {
  Fixture f;
  const char* u = "0123456789ABCDEF0123456789ABCDEF";
  for (int i = 0; i < 4; ++i) {
    f.port.queueResponse(std::string("OK+Get:0x") + std::string(u + i * 8, 8));
  }
  iBeaconUUID result{};
  UartStatus st{};
  f.driver.getIBeaconUUID(result, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(std::memcmp(result.data(), u, 32) == 0);
}

HMT_TEST(set_and_get_ibeacon_major_version) {
  Fixture f;
  VersionType v{};
  std::memcpy(v.data(), "0001", 4);
  f.port.queueResponse("OK+Set:0x0001");
  UartStatus st{};
  f.driver.setIBeaconMajorVersion(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+MARJ0x0001");

  Fixture f2;
  f2.port.queueResponse("OK+Get:0x0001");
  VersionType got{};
  UartStatus st2{};
  f2.driver.getIBeaconMajorVersion(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "0001", 4) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+MARJ?");
}

HMT_TEST(set_and_get_ibeacon_minor_version) {
  Fixture f;
  VersionType v{};
  std::memcpy(v.data(), "00FF", 4);
  f.port.queueResponse("OK+Set:0x00FF");
  UartStatus st{};
  f.driver.setIBeaconMinorVersion(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+MINO0x00FF");

  Fixture f2;
  f2.port.queueResponse("OK+Get:0x00FF");
  VersionType got{};
  UartStatus st2{};
  f2.driver.getIBeaconMinorVersion(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "00FF", 4) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+MINO?");
}

HMT_TEST(set_and_get_ibeacon_measured_power) {
  Fixture f;
  MeasuredPower v{};
  std::memcpy(v.data(), "C5", 2);
  f.port.queueResponse("OK+Set:0xC5");
  UartStatus st{};
  f.driver.setIBeaconMeasuredPower(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+MEAS0xC5");

  Fixture f2;
  f2.port.queueResponse("OK+Get:0xC5");
  MeasuredPower got{};
  UartStatus st2{};
  f2.driver.getIBeaconMeasuredPower(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "C5", 2) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+MEAS?");
}

HMT_TEST(get_sensor_work_interval_single_digit) {
  Fixture f;
  f.port.queueResponse(std::string("OK+Get:5"));
  WorkInterval out{};
  UartStatus st{};
  f.driver.getSensorWorkInterval(out, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(out[0] == '0');
  HMT_CHECK(out[1] == '5');
  HMT_CHECK(f.port.transmittedString() == "AT+RAT??");
}

HMT_TEST(get_sensor_work_interval_two_digits) {
  Fixture f;
  f.port.queueResponse("OK+Get:12");
  WorkInterval out{};
  UartStatus st{};
  f.driver.getSensorWorkInterval(out, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(std::string(out.begin(), out.end()) == "12");
}

HMT_TEST(get_sensor_temperature_and_humidity_parses_six_digits) {
  Fixture f;
  f.port.queueResponse("OK+Get:023045");
  unsigned t = 0, h = 0;
  UartStatus st{};
  f.driver.getSensorTemperatureAndHumidity(t, h, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(t, 23u);
  HMT_CHECK_EQ(h, 45u);
  HMT_CHECK(f.port.transmittedString() == "AT+TEHU?");
}

HMT_TEST(get_module_temperature_reads_seven_bytes) {
  Fixture f;
  f.port.queueResponse(std::string("OK+Get:25.5   ", 7 + 7));
  InternalTemperatureType t{};
  UartStatus st{};
  f.driver.getModuleTemperature(t, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(std::string(t.begin(), t.end()) == "25.5   ");
  HMT_CHECK(f.port.transmittedString() == "AT+TEMP?");
}

HMT_TEST(set_and_get_discovery_time) {
  Fixture f;
  f.port.queueResponse("OK+Set:7");
  UartStatus st{};
  f.driver.setDiscoveryTime(7, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+SCAN7");

  Fixture f2;
  f2.port.queueResponse("OK+Get:7");
  std::uint8_t t = 0;
  UartStatus st2{};
  f2.driver.getDiscoveryTime(t, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK_EQ(t, 7);
  HMT_CHECK(f2.port.transmittedString() == "AT+SCAN?");

  Fixture f3;
  f3.port.queueResponse("OK+Get:X");
  std::uint8_t t3 = 0;
  UartStatus st3{};
  f3.driver.getDiscoveryTime(t3, st3);
  HMT_CHECK(st3 == UartStatus::Err_Error);
}

HMT_TEST(set_and_get_pios_output_status) {
  Fixture f;
  PIONumbers v{};
  std::memcpy(v.data(), "100", 3);
  f.port.queueResponse("OK+Set:100");
  UartStatus st{};
  f.driver.setPIOsOutputStatus(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+MPIO100");

  Fixture f2;
  f2.port.queueResponse("OK+PIO?100");
  PIONumbers got{};
  UartStatus st2{};
  f2.driver.getPIOsOutputStatus(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "100", 3) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+PIO??");
}

HMT_TEST(set_pio_collection_rate_pads_single_digit) {
  Fixture f;
  f.port.queueResponse("OK+Get:05");
  UartStatus st{};
  f.driver.setPIOCollectionRate(5, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+CYC05");

  Fixture f2;
  f2.port.queueResponse("OK+Get:12");
  UartStatus st2{};
  f2.driver.setPIOCollectionRate(12, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(f2.port.transmittedString() == "AT+CYC12");
}

HMT_TEST(get_pio_collection_rate_parses_one_and_two_digits) {
  Fixture f;
  f.port.queueResponse(std::string("OK+Get:7"));
  PIOCollectionRate rate = 0;
  UartStatus st{};
  f.driver.getPIOCollectionRate(rate, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(rate, 7);

  Fixture f2;
  f2.port.queueResponse("OK+Get:12");
  PIOCollectionRate rate2 = 0;
  UartStatus st2{};
  f2.driver.getPIOCollectionRate(rate2, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK_EQ(rate2, 12);

  Fixture f3;
  f3.port.queueResponse("OK+Get:ZZ");
  PIOCollectionRate rate3 = 0;
  UartStatus st3{};
  f3.driver.getPIOCollectionRate(rate3, st3);
  HMT_CHECK(st3 == UartStatus::Err_Error);
}

HMT_TEST(set_and_get_power_pin_output) {
  Fixture f;
  PIONumbers v{};
  std::memcpy(v.data(), "100", 3);
  f.port.queueResponse("OK+Get:100");
  UartStatus st{};
  f.driver.setPowerPinOutput(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+BEFC100");

  Fixture f2;
  f2.port.queueResponse("OK+Get:100");
  PIONumbers got{};
  UartStatus st2{};
  f2.driver.getPowerPinOutput(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "100", 3) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+BEFC?");
}

HMT_TEST(set_and_get_connect_pin_output) {
  Fixture f;
  PIONumbers v{};
  std::memcpy(v.data(), "010", 3);
  f.port.queueResponse("OK+Get:010");
  UartStatus st{};
  f.driver.setConnectPinOutput(v, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+AFTC010");

  Fixture f2;
  f2.port.queueResponse("OK+Get:010");
  PIONumbers got{};
  UartStatus st2{};
  f2.driver.getConnectPinOutput(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "010", 3) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+AFTC?");
}

HMT_TEST(set_and_get_pin_code) {
  Fixture f;
  PINType pin{};
  std::memcpy(pin.data(), "123456", 6);
  f.port.queueResponse("OK+Set:123456");
  UartStatus st{};
  f.driver.setPinCode(pin, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+PASS123456");

  Fixture f2;
  f2.port.queueResponse("OK+Get:123456");
  PINType got{};
  UartStatus st2{};
  f2.driver.getPinCode(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "123456", 6) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+PASS?");
}

HMT_TEST(set_and_get_connect_remote_device_timeout) {
  Fixture f;
  ConnectTimeout timeout{};
  std::memcpy(timeout.data(), "000500", 6);
  f.port.queueResponse("OK+Set:000500");
  UartStatus st{};
  f.driver.setConnectRemoteDeviceTimeout(timeout, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+TCON000500");

  Fixture f2;
  f2.port.queueResponse("OK+Get:000500");
  ConnectTimeout got{};
  UartStatus st2{};
  f2.driver.getConnectRemoteDeviceTimeout(got, st2);
  HMT_CHECK(st2 == UartStatus::Ok);
  HMT_CHECK(std::memcmp(got.data(), "000500", 6) == 0);
  HMT_CHECK(f2.port.transmittedString() == "AT+TCON?");
}

HMT_TEST(disable_characteristic_notify_sends_handle) {
  Fixture f;
  f.port.queueResponse("OK+SEND-OK");
  HandleType h{};
  std::memcpy(h.data(), "0012", 4);
  UartStatus st{};
  NotifyResponse resp = NotifyResponse::Data_Er;
  f.driver.disableCharacteristicNotify(h, st, resp);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(resp == NotifyResponse::Send_Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+NOTIFYOFF0012");
}

HMT_TEST(disable_characteristic_notify_reports_send_error) {
  Fixture f;
  f.port.queueResponse("GARBAGE!");
  HandleType h{};
  std::memcpy(h.data(), "0012", 4);
  UartStatus st{};
  NotifyResponse resp = NotifyResponse::Send_Ok;
  f.driver.disableCharacteristicNotify(h, st, resp);
  HMT_CHECK(resp == NotifyResponse::Send_Er);
}

HMT_TEST(read_characteristic_notify_response_decodes_all_branches) {
  {
    Fixture f;
    f.port.queueResponse("OK+SEND-OK");
    UartStatus st = UartStatus::Ok;
    NotifyResponse resp = NotifyResponse::Data_Er;
    f.driver.readCharacteristicNotifyResponse(st, resp);
    HMT_CHECK(st == UartStatus::Ok);
    HMT_CHECK(resp == NotifyResponse::Send_Ok);
  }
  {
    Fixture f;
    f.port.queueResponse("OK+DATA-ER");
    UartStatus st = UartStatus::Ok;
    NotifyResponse resp = NotifyResponse::Send_Ok;
    f.driver.readCharacteristicNotifyResponse(st, resp);
    HMT_CHECK(resp == NotifyResponse::Data_Er);
  }
  {
    Fixture f;
    f.port.queueResponse("SOMETHINGELSE!");
    UartStatus st = UartStatus::Ok;
    NotifyResponse resp = NotifyResponse::Send_Ok;
    f.driver.readCharacteristicNotifyResponse(st, resp);
    HMT_CHECK(resp == NotifyResponse::Send_Er);
  }
  {
    Fixture f;
    UartStatus st = UartStatus::Err_Timeout;
    NotifyResponse resp = NotifyResponse::Send_Ok;
    f.driver.readCharacteristicNotifyResponse(st, resp);
    HMT_CHECK(st == UartStatus::Err_Timeout);
    HMT_CHECK(resp == NotifyResponse::Send_Ok);
    HMT_CHECK(f.port.rxChunks.empty());
  }
}

HMT_TEST(read_characteristic_notify_sends_readdata_and_decodes) {
  Fixture f;
  f.port.queueResponse("OK+SEND-OK");
  HandleType h{};
  std::memcpy(h.data(), "00AB", 4);
  UartStatus st{};
  NotifyResponse resp = NotifyResponse::Send_Er;
  f.driver.readCharacteristicNotify(h, st, resp);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(resp == NotifyResponse::Send_Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+READDATA00AB");
}


HMT_TEST(query_battery_information_rejects_non_numeric_payload) {
  Fixture f;
  std::string reply = "OK+Get:AB";
  reply.push_back('\0');
  f.port.queueResponse(reply);
  unsigned pct = 0;
  UartStatus st{};
  f.driver.queryBatteryInformation(pct, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(get_uart_baud_rate_rejects_invalid_wire_byte) {
  Fixture f;
  f.port.queueResponse("OK+Get:Z");
  UARTBaudRate rate{};
  UartStatus st{};
  f.driver.getUartBaudRate(rate, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(get_sensor_temperature_and_humidity_rejects_non_numeric) {
  Fixture f;
  f.port.queueResponse("OK+Get:ZZZZZZ");
  unsigned t = 0, h = 0;
  UartStatus st{};
  f.driver.getSensorTemperatureAndHumidity(t, h, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(pio_output_status_rejects_unexpected_byte) {
  Fixture f;
  f.port.queueResponse("OK+Get:X");
  PIOOutput out = PIOOutput::Low;
  UartStatus st{};
  f.driver.getPIOOutputStatus(1, out, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(pio_output_status_other_pin_rejects_unexpected_byte) {
  Fixture f;
  f.port.queueResponse("OK+PIO2:X");
  PIOOutput out = PIOOutput::Low;
  UartStatus st{};
  f.driver.getPIOOutputStatus(2, out, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(get_bond_mode_rejects_invalid_wire_byte) {
  Fixture f;
  f.port.queueResponse("OK+Get:Z");
  BondMode mode{};
  UartStatus st{};
  f.driver.getBondMode(mode, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(receive_into_without_handler_reports_error) {
  FakeUartPort port;
  Hm11Driver driver(port, ReceiveHandler{});
  UartStatus st{};
  driver.test(st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_MAIN()
