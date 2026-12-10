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

HMT_MAIN()
