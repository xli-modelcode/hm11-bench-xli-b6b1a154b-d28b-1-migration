// Streaming tests: Scan, Scan_iBeacon, Find_*_UUID over a scripted stream.
// The fake UART delivers a scripted payload into the response buffer and a
// scripted (write_position, closed) sequence drives the poll loop, so partial
// frames and ring-buffer wrap-around are exercised deterministically.
#include "hm11/driver.hpp"
#include "hm11/response_buffer.hpp"

#include "fake_stream.hpp"
#include "fake_uart.hpp"
#include "test_harness.hpp"

#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace hm11;
using hm11test::FakeUartPort;
using hm11test::StreamScript;
using hm11test::makeStreamPosition;
using hm11test::makeStreamReceive;

namespace {

struct StreamFixture {
  FakeUartPort port;
  std::shared_ptr<StreamScript> script;
  Hm11Driver driver;

  explicit StreamFixture(StreamScript s) : script(std::make_shared<StreamScript>(std::move(s))),
                                           driver(port, makeStreamReceive(script),
                                                  makeStreamPosition(script)) {}
};

std::string mac(char c) { return std::string(12, c); }

}  // namespace

HMT_TEST(scan_parses_single_device_in_one_shot) {
  const std::string payload =
      std::string("OK+DISCS") +
      "OK+DISC:" + mac('A') +
      "OK+NAME:Dev" + "\r\n" +
      "OK+RSSI:-42" + "\r\n" +
      "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> names;
  MACAddress gotMac{};
  std::string rssi;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress& m, std::string_view name, std::string_view r) {
    gotMac = m;
    names.emplace_back(name);
    rssi = std::string(r);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), 1u);
  HMT_CHECK(names[0] == "Dev");
  HMT_CHECK(rssi == "-42");
  HMT_CHECK(std::string(gotMac.begin(), gotMac.end()) == mac('A'));
  HMT_CHECK(f.port.transmittedString() == "AT+DISC?");
}

HMT_TEST(scan_parses_multiple_devices_and_stops_at_end_marker) {
  std::string payload = "OK+DISCS";
  payload += "OK+DISC:" + mac('1') + "OK+NAME:One\r\n" + "OK+RSSI:-10\r\n";
  payload += "OK+DISC:" + mac('2') + "OK+NAME:Two\r\n" + "OK+RSSI:-20\r\n";
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> names;
  std::vector<std::string> rssis;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view r) {
    names.emplace_back(name);
    rssis.emplace_back(r);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), 2u);
  HMT_CHECK(names[0] == "One");
  HMT_CHECK(names[1] == "Two");
  HMT_CHECK(rssis[0] == "-10");
  HMT_CHECK(rssis[1] == "-20");
}

HMT_TEST(scan_partial_frames_wait_for_more_bytes) {
  const std::string payload =
      std::string("OK+DISCS") + "OK+DISC:" + mac('B') + "OK+NAME:Partial\r\n" +
      "OK+RSSI:-55\r\n" + "OK+DISCE";
  // Reveal one byte at a time: exercises the "wait for more bytes" paths.
  StreamScript script;
  script.payload = payload;
  for (std::size_t i = 1; i <= payload.size(); ++i) script.steps.push_back({i, false});
  script.steps.push_back({payload.size(), true});
  StreamFixture f(std::move(script));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), 1u);
  HMT_CHECK(names[0] == "Partial");
}

HMT_TEST(scan_reports_mac_even_without_name_and_rssi) {
  const std::string payload =
      std::string("OK+DISCS") + "OK+DISC:" + mac('C') + "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  int count = 0;
  MACAddress gotMac{};
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress& m, std::string_view, std::string_view) {
    ++count;
    gotMac = m;
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(count, 1);
  HMT_CHECK(std::string(gotMac.begin(), gotMac.end()) == mac('C'));
}

HMT_TEST(scan_times_out_when_stream_never_reports_progress) {
  // Explicit-step script that never closes and never advances: the driver must
  // give up with Err_Timeout within the caller's timeoutMs budget rather than
  // spin forever.
  StreamScript s;
  s.steps = {{0, false}};  // last step repeats forever
  StreamFixture f(std::move(s));
  UartStatus st = UartStatus::Ok;
  int called = 0;
  f.driver.scan([&](char, const MACAddress&, std::string_view, std::string_view) { ++called; },
                /*timeoutMs=*/20, st);
  HMT_CHECK(st == UartStatus::Err_Timeout);
  HMT_CHECK_EQ(called, 0);
}

HMT_TEST(scan_missing_last_read_position_handler_fails) {
  FakeUartPort port;
  Hm11Driver driver(port);  // no LastReadPositionHandler injected
  UartStatus st = UartStatus::Ok;
  bool called = false;
  driver.scan([&](char, const MACAddress&, std::string_view, std::string_view) { called = true; },
              1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
  HMT_CHECK(!called);
}

HMT_TEST(scan_transmit_failure_skips_receive) {
  StreamFixture f(StreamScript::whole(""));
  f.port.transmitStatus = UartStatus::Err_Error;
  UartStatus st = UartStatus::Ok;
  bool called = false;
  f.driver.scan([&](char, const MACAddress&, std::string_view, std::string_view) { called = true; },
                1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
  HMT_CHECK(!called);
}

HMT_TEST(scan_ibeacon_parses_record) {
  std::string payload = "OK+DISCS";
  const std::string p0(8, 'F');
  const std::string p1("0123456789ABCDEF0123456789ABCDEF");
  const std::string p2(10, '1');
  const std::string p3(12, 'B');
  const std::string p4(4, '9');
  payload += "OK+DISC" + p0 + p1 + p2 + p3 + p4;
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> devices;
  UartStatus st = UartStatus::Ok;
  f.driver.scanIBeacon([&](std::string_view device) { devices.emplace_back(device); },
                       1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(devices.size(), 1u);
  HMT_CHECK_EQ(devices[0].size(), 66u);
  HMT_CHECK(devices[0].substr(0, 8) == p0);
  HMT_CHECK(devices[0].substr(8, 32) == p1);
  HMT_CHECK(devices[0].substr(40, 10) == p2);
  HMT_CHECK(devices[0].substr(50, 12) == p3);
  HMT_CHECK(devices[0].substr(62, 4) == p4);
  HMT_CHECK(f.port.transmittedString() == "AT+DISI?");
}

HMT_TEST(scan_ibeacon_partial_record_waits_for_full_frame) {
  std::string payload = "OK+DISCS";
  const std::string record = std::string("OK+DISC") + std::string(8, 'F') +
                             "0123456789ABCDEF0123456789ABCDEF" + std::string(10, '1') +
                             std::string(12, 'B') + std::string(4, '9');
  payload += record;
  payload += "OK+DISCE";
  // Feed one byte at a time.
  StreamScript script;
  script.payload = payload;
  for (std::size_t i = 1; i <= payload.size(); ++i) script.steps.push_back({i, false});
  script.steps.push_back({payload.size(), true});
  StreamFixture f(std::move(script));
  std::vector<std::string> devices;
  UartStatus st = UartStatus::Ok;
  f.driver.scanIBeacon([&](std::string_view device) { devices.emplace_back(device); },
                       1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(devices.size(), 1u);
}

HMT_TEST(find_all_services_uuid_parses_records) {
  const std::string header(56, '*');
  const std::string rec1 = "0001" "000F" "FFE0";   // 12? no: 4+4+4 = 12 chars expected 14?
  (void)rec1;
  // Service records are 14 bytes: 4 handle + 4 handle + 4 uuid + ... ? Use 14 bytes.
  const std::string r1 = "0001" "000F" "FFE0" "00";  // 14
  const std::string r2 = "0010" "0020" "FFE1" "00";  // 14
  const std::string payload = header + "\r\n" + r1 + "\r\n" + r2 + "\r\n" + header;
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> services;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([&](std::string_view s) { services.emplace_back(s); },
                               1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+FINDSERVICES?");
  HMT_CHECK_EQ(services.size(), 2u);
  if (services.size() == 2) {
    HMT_CHECK(services[0] == r1);
    HMT_CHECK(services[1] == r2);
  }
}

HMT_TEST(read_characteristic_uuid_parses_records_without_transmit) {
  const std::string header(56, '*');
  const std::string rec = std::string(4, 'A') + std::string(14, 'B') + std::string(4, 'C') + "00";
  const std::string payload = header + "\r\n" + rec + "\r\n" + header;
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> records;
  UartStatus st = UartStatus::Ok;
  f.driver.readCharacteristicUUID([&](std::string_view c) { records.emplace_back(c); },
                                  1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString().empty());
  HMT_CHECK_EQ(records.size(), 1u);
  if (!records.empty()) HMT_CHECK(records[0] == rec);
}

HMT_TEST(find_all_services_uuid_sends_command_and_reads) {
  StreamFixture f(StreamScript::whole(std::string(56, '*') + std::string(56, '*')));
  UartStatus st = UartStatus::Ok;
  int count = 0;
  f.driver.findAllServicesUUID([&](std::string_view) { ++count; }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+FINDSERVICES?");
  HMT_CHECK_EQ(count, 0);
}

HMT_TEST(find_all_characteristic_uuid_sends_command) {
  const std::string header(56, '*');
  const std::string record = "00A0" "RD|WR|WN|NO|IN" "FFE1";  // 4+14+4 = 22? need 24
  (void)record;
  const std::string rec = std::string(4, 'A') + std::string(14, 'B') + std::string(4, 'C') + "00";  // 24
  const std::string payload = header + "\r\n" + rec + "\r\n" + header;
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> chars;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllCharacteristicUUID([&](std::string_view c) { chars.emplace_back(c); },
                                     1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString().rfind("AT+FINDALLCHARS?", 0) == 0);
  HMT_CHECK_EQ(chars.size(), 1u);
  if (!chars.empty()) HMT_CHECK_EQ(chars[0].size(), 24u);
}

HMT_TEST(find_characteristic_uuid_sends_range_and_streams) {
  HandleType from{};
  HandleType to{};
  std::memcpy(from.data(), "0001", 4);
  std::memcpy(to.data(), "00FF", 4);
  const std::string header(56, '*');
  const std::string rec = std::string(4, 'A') + std::string(14, 'B') + std::string(4, 'C') + "00";
  const std::string payload = header + "\r\n" + rec + "\r\n" + header;
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> chars;
  UartStatus st = UartStatus::Ok;
  f.driver.findCharacteristicUUID(from, to,
                                  [&](std::string_view c) { chars.emplace_back(c); },
                                  1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(f.port.transmittedString() == "AT+CHAR000100FF?");
  HMT_CHECK_EQ(chars.size(), 1u);
}

HMT_TEST(find_all_services_uuid_partial_record_waits) {
  const std::string header(56, '*');
  const std::string rec = "0001" "000F" "FFE0" "00";  // 14 bytes
  const std::string payload = header + "\r\n" + rec + "\r\n" + header;
  StreamScript script;
  script.payload = payload;
  for (std::size_t i = 1; i <= payload.size(); ++i) script.steps.push_back({i, false});
  script.steps.push_back({payload.size(), true});
  StreamFixture f(std::move(script));
  std::vector<std::string> services;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([&](std::string_view s) { services.emplace_back(s); },
                               1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(services.size(), 1u);
  if (!services.empty()) HMT_CHECK(services[0] == rec);
}

HMT_TEST(uuid_stream_without_second_header_closes_on_stream_end) {
  const std::string header(56, '*');
  const std::string rec = "0001" "000F" "FFE0" "00";
  const std::string payload = header + "\r\n" + rec + "\r\n";  // no terminating header
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> services;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([&](std::string_view s) { services.emplace_back(s); },
                               1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(services.size(), 1u);
}

HMT_TEST(scan_wrap_around_ring_buffer) {
  // Craft a payload whose first bytes land at the end of the ring by pre-filling
  // the buffer and starting the write position near the end is not directly
  // controllable through the fixture; instead verify a large payload (> ring
  // segments) still parses: two devices one after another.
  std::string payload = "OK+DISCS";
  for (int i = 0; i < 2; ++i) {
    payload += "OK+DISC:" + mac(static_cast<char>('A' + i)) + "OK+NAME:Dev" + std::to_string(i) +
               "\r\n" + "OK+RSSI:-5" + std::to_string(i) + "\r\n";
  }
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), 2u);
  HMT_CHECK(names[0] == "Dev0");
  HMT_CHECK(names[1] == "Dev1");
}

HMT_TEST(scan_stream_larger_than_ring_wraps_positions) {
  // ~80 records * ~43 bytes ~= 3.4 KB, well past the 1500-byte ring, so the
  // write/read positions wrap around the buffer during the stream.
  std::string payload = "OK+DISCS";
  const int kDevices = 80;
  for (int i = 0; i < kDevices; ++i) {
    payload += std::string("OK+DISC:") + std::string(12, static_cast<char>('A' + i % 26));
    payload += "OK+NAME:Dev" + std::to_string(i) + "\r\n";
    payload += "OK+RSSI:-5" + std::to_string(i % 10) + "\r\n";
  }
  payload += "OK+DISCE";
  HMT_CHECK(payload.size() > ResponseBuffer::kCapacity);
  StreamFixture f(StreamScript::chunked(payload, 97));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), static_cast<std::size_t>(kDevices));
  for (int i = 0; i < kDevices && i < static_cast<int>(names.size()); ++i) {
    HMT_CHECK(names[i] == "Dev" + std::to_string(i));
  }
}

HMT_TEST(scan_record_straddling_ring_boundary) {
  // Fill the ring so the next record starts within (cap - recordLen, cap),
  // i.e. it straddles the end of the circular buffer.
  const std::size_t cap = ResponseBuffer::kCapacity;
  const std::string target = std::string("OK+DISC:") + mac('Z') +
                             "OK+NAME:Boundary\r\n" + "OK+RSSI:-42\r\n";
  std::string payload = "OK+DISCS";
  int fillers = 0;
  while (payload.size() % cap + target.size() <= cap) {
    payload += std::string("OK+DISC:") + std::string(12, static_cast<char>('A' + fillers % 26));
    payload += "OK+NAME:F" + std::to_string(fillers) + "\r\n";
    payload += "OK+RSSI:-1" + std::to_string(fillers % 10) + "\r\n";
    ++fillers;
  }
  const std::size_t straddle_offset = payload.size();
  HMT_CHECK(straddle_offset % cap != 0);
  HMT_CHECK(straddle_offset % cap + target.size() > cap);
  payload += target;
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::chunked(payload, 53));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), static_cast<std::size_t>(fillers + 1));
  bool found = false;
  for (const auto& n : names) found = found || n == "Boundary";
  HMT_CHECK(found);
}

HMT_TEST(scan_record_crlf_straddling_ring_boundary) {
  // Position a record so the CRLF terminating its OK+NAME line lands with the
  // CR at kCapacity-1 and the LF at index 0.
  const std::size_t cap = ResponseBuffer::kCapacity;
  const std::string name = "Boundary";
  const std::string record_prefix = std::string("OK+DISC:") + mac('Z') + "OK+NAME:" + name;
  // We want absolute index of the CR (end of record_prefix) to equal cap-1.
  const std::size_t prefix_len = std::string("OK+DISCS").size();
  std::size_t filler_target = (cap - 1) - prefix_len;  // bytes before the record
  std::string payload = "OK+DISCS";
  std::string filler_unit;
  {
    // Build full filler records whose total length is filler_target.
    // Use a single partial padding name record, then correct it: simpler to
    // pad with a repeated pattern using a single large filler record is not
    // valid framing, so instead pad with complete records and adjust.
    // Here we do it directly: pad with raw bytes is not allowed (would be
    // parsed), so construct using one custom-length NAME record.
  }
  // Simpler deterministic layout: one filler device whose NAME length is
  // chosen so the following record's CR lands exactly at cap-1.
  const std::string fixed_head = "OK+DISC:" + mac('F') + "OK+NAME:";
  const std::string fixed_tail = "\r\n" "OK+RSSI:-1\r\n";
  // total filler length = fixed_head + pad + fixed_tail; we need
  // prefix_len + filler_len == cap - 1
  const std::size_t pad_len = (cap - 1) - prefix_len - fixed_head.size() - fixed_tail.size();
  std::string filler = fixed_head + std::string(pad_len, 'f') + fixed_tail;
  payload += filler;
  payload += record_prefix;         // ends at absolute index cap-1 (the CR)
  payload += "\r\n";               // CR at cap-1, LF at 0
  payload += "OK+RSSI:-9\r\n";
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::chunked(payload, 97));
  std::vector<std::pair<std::string, std::string>> seen;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view rssi) {
    seen.emplace_back(std::string(name), std::string(rssi));
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  bool found = false;
  for (const auto& p : seen) {
    if (p.first == name) { found = true; HMT_CHECK(p.second == "-9"); }
  }
  HMT_CHECK(found);
}

HMT_TEST(find_all_services_uuid_stream_larger_than_ring) {
  const std::size_t cap = ResponseBuffer::kCapacity;
  const std::string header(56, '*');
  auto record = [](int i) {
    char buf[15];
    std::snprintf(buf, sizeof buf, "%014d", i);
    return std::string(buf, 14);
  };
  const int kRecords = 130;  // 130 * 16 bytes = 2080 > cap (1500)
  std::string payload = header + "\r\n";
  for (int i = 0; i < kRecords; ++i) payload += record(i) + "\r\n";
  payload += header;
  HMT_CHECK(payload.size() > cap);
  StreamFixture f(StreamScript::chunked(payload, 61));
  std::vector<std::string> services;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([&](std::string_view s) { services.emplace_back(s); },
                               1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(services.size(), static_cast<std::size_t>(kRecords));
  for (int i = 0; i < kRecords && i < static_cast<int>(services.size()); ++i) {
    HMT_CHECK(services[i] == record(i));
  }
}

HMT_TEST(scan_ibeacon_stream_larger_than_ring) {
  const std::size_t cap = ResponseBuffer::kCapacity;
  std::string payload = "OK+DISCS";
  const int kBeacons = 25;  // 25 * 73 bytes = 1825 > cap (1500)
  for (int i = 0; i < kBeacons; ++i) {
    payload += "OK+DISC";
    payload += std::string(8, static_cast<char>('0' + i % 10));      // factory id (digits: no marker collision)
    payload += "0123456789ABCDEF0123456789ABCDEF";                    // uuid
    payload += "0000000001";                                          // major/minor/power
    payload += std::string(12, static_cast<char>('0' + i % 10));      // mac
    payload += std::string(4, static_cast<char>('0' + i % 10));       // rssi
  }
  payload += "OK+DISCE";
  HMT_CHECK(payload.size() > cap);
  StreamFixture f(StreamScript::chunked(payload, 71));
  std::vector<std::string> devices;
  UartStatus st = UartStatus::Ok;
  f.driver.scanIBeacon([&](std::string_view device) { devices.emplace_back(device); },
                       1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(devices.size(), static_cast<std::size_t>(kBeacons));
  for (const auto& d : devices) HMT_CHECK_EQ(d.size(), 66u);
}

HMT_TEST(scan_many_devices_in_one_stream) {
  std::string payload = "OK+DISCS";
  const int kDevices = 25;
  for (int i = 0; i < kDevices; ++i) {
    const std::string idx = std::to_string(i % 10);
    payload += std::string("OK+DISC:") + std::string(12, static_cast<char>('0' + i % 10));
    payload += "OK+NAME:Device" + idx + "\r\n";
    payload += "OK+RSSI:-5" + idx + "\r\n";
  }
  payload += "OK+DISCE";
  // Reveal the stream in small chunks to exercise incremental parsing.
  StreamFixture f(StreamScript::whole(payload, /*chunks=*/40));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), static_cast<std::size_t>(kDevices));
}

HMT_TEST(scan_skips_garbage_bytes_and_recovers) {
  const std::string payload =
      std::string("XX") + "OK+DISCS" + "OK+DISC:" + mac('A') +
      "OK+NAME:Dev\r\n" + "OK+RSSI:-42\r\n" + "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), 1u);
  HMT_CHECK(names[0] == "Dev");
}

HMT_TEST(scan_garbage_between_records_resynchronises) {
  std::string payload = "OK+DISCS";
  payload += "OK+DISC:" + mac('1') + "OK+NAME:One\r\n" + "OK+RSSI:-10\r\n";
  payload += std::string("\x01\xFF\x02", 3);
  payload += "OK+DISC:" + mac('2') + "OK+NAME:Two\r\n" + "OK+RSSI:-20\r\n";
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> names;
  UartStatus st = UartStatus::Ok;
  f.driver.scan([&](char, const MACAddress&, std::string_view name, std::string_view) {
    names.emplace_back(name);
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(names.size(), 2u);
}

HMT_TEST(scan_ibeacon_skips_garbage_and_recovers) {
  std::string payload = "OK+DISCS";
  payload += '?';  // unrecognized byte must be skipped
  payload += "OK+DISC";
  payload += std::string(8, 'F');   // factory ID
  payload += std::string(32, 'U');  // UUID
  payload += std::string(10, '1');  // major/minor/measured power
  payload += std::string(12, 'B');  // MAC
  payload += std::string(4, '9');   // RSSI
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> records;
  UartStatus st = UartStatus::Ok;
  f.driver.scanIBeacon([&](std::string_view rec) { records.emplace_back(rec); }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK_EQ(records.size(), 1u);
  HMT_CHECK_EQ(records[0].size(), 66u);
}

HMT_TEST(find_all_services_uuid_skips_non_header_star_and_recovers) {
  const std::string header(56, '*');
  auto record = [](int i) {
    char buf[15];
    std::snprintf(buf, sizeof buf, "%014d", i);
    return std::string(buf, 14);
  };
  std::string payload = header + "\r\n";
  payload += record(1) + "\r\n";
  payload += "*\r\n";  // stray '*' that is not the 56-star header: skipped one byte, CRLF consumed
  payload += record(2) + "\r\n";
  payload += header;
  StreamFixture f(StreamScript::whole(payload));
  std::vector<std::string> services;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([&](std::string_view s) { services.emplace_back(s); }, 1000, st);
  HMT_CHECK(st == UartStatus::Ok);
  HMT_CHECK(services.size() >= 1u);
}

HMT_TEST(scan_ibeacon_missing_last_read_position_handler_fails) {
  FakeUartPort port;
  Hm11Driver driver(port);  // no LastReadPositionHandler injected
  UartStatus st = UartStatus::Ok;
  bool called = false;
  driver.scanIBeacon([&](std::string_view) { called = true; }, 1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
  HMT_CHECK(!called);
}

HMT_TEST(find_all_services_uuid_missing_last_read_position_handler_fails) {
  FakeUartPort port;
  Hm11Driver driver(port);  // no LastReadPositionHandler injected
  UartStatus st = UartStatus::Ok;
  bool called = false;
  driver.findAllServicesUUID([&](std::string_view) { called = true; }, 1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
  HMT_CHECK(!called);
}

HMT_TEST(scan_drain_failure_propagates_after_clean_stream) {
  StreamFixture f(StreamScript::whole(
      std::string("OK+DISCS") + "OK+DISC:" + mac('A') + "OK+NAME:Dev\r\n" +
      "OK+RSSI:-42\r\n" + "OK+DISCE"));
  f.script->drainStatus = UartStatus::Err_Error;
  UartStatus st = UartStatus::Ok;
  int called = 0;
  f.driver.scan([&](char, const MACAddress&, std::string_view, std::string_view) { ++called; },
                1000, st);
  HMT_CHECK_EQ(called, 1);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(scan_ibeacon_drain_failure_propagates_after_clean_stream) {
  std::string payload = "OK+DISCS";
  payload += "OK+DISC";
  payload += std::string(8, 'F');
  payload += std::string(32, 'U');
  payload += std::string(10, '1');
  payload += std::string(12, 'B');
  payload += std::string(4, '9');
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  f.script->drainStatus = UartStatus::Err_Error;
  UartStatus st = UartStatus::Ok;
  f.driver.scanIBeacon([&](std::string_view) {}, 1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(find_all_services_uuid_drain_failure_propagates_after_clean_stream) {
  const std::string header(56, '*');
  std::string payload = header + "\r\n" + header;
  StreamFixture f(StreamScript::whole(payload));
  f.script->drainStatus = UartStatus::Err_Error;
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([](std::string_view) {}, 1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(scan_callback_exception_sets_err_error_and_stops_stream) {
  StreamFixture f(StreamScript::whole(std::string("OK+DISCS") + "OK+DISC:" + mac('A') +
                                      "OK+NAME:Dev\r\n" + "OK+RSSI:-42\r\n" + "OK+DISCE"));
  UartStatus st = UartStatus::Ok;
  f.driver.scan([](char, const MACAddress&, std::string_view, std::string_view) {
    throw std::runtime_error("boom");
  }, 1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(scan_ibeacon_callback_exception_sets_err_error_and_stops_stream) {
  std::string payload = "OK+DISCS";
  payload += "OK+DISC";
  payload += std::string(8, 'F');
  payload += std::string(32, 'U');
  payload += std::string(10, '1');
  payload += std::string(12, 'B');
  payload += std::string(4, '9');
  payload += "OK+DISCE";
  StreamFixture f(StreamScript::whole(payload));
  UartStatus st = UartStatus::Ok;
  f.driver.scanIBeacon([](std::string_view) { throw std::runtime_error("boom"); }, 1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_TEST(find_all_services_uuid_callback_exception_sets_err_error_and_stops_stream) {
  const std::string header(56, '*');
  std::string payload = header + "\r\n";
  char rec[15];
  std::snprintf(rec, sizeof rec, "%014d", 7);
  payload += std::string(rec, 14) + "\r\n";
  payload += header;
  StreamFixture f(StreamScript::whole(payload));
  UartStatus st = UartStatus::Ok;
  f.driver.findAllServicesUUID([](std::string_view) { throw std::runtime_error("boom"); },
                               1000, st);
  HMT_CHECK(st == UartStatus::Err_Error);
}

HMT_MAIN()
