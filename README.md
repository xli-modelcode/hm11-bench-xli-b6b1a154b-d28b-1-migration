# hm11-bench-xli-b6b1a154b-d28b-1-migration
## Status

The full Ada HM-11/CC2541 driver surface is ported and the suite is green:

- `hm11/protocol.hpp` — enum ↔ wire-code mapping tables (`toWire` / `fromWire`),
  `SendDataMethod`/`SendDataCharacteristic` two-character codes, and the
  `ConnectResult` character decoder.
- `hm11/driver.hpp` / `src/driver.cpp` — `Hm11Driver`, a translation of the Ada
  `HM11` package surface, including the streaming operations: low-level `transmit`,
  `checkResponse`, `transmitAndCheck`, `defaultReceiveHandler` wiring, and all
  simple set/get commands (role, advertising, white list, battery, UART,
  link-layer, iBeacon, work mode, sensor/pin, GATT simple commands, notify
  enable/disable/read, `Set_Method_And_Characteristic_Handle`,
  `Send_Data_To_Characteristic`).
- Streaming commands (`Scan`, `Scan_iBeacon`, `Find_All_Services_UUID`,
  `Find_All_Characteristic_UUID`, `Find_Characteristic_UUID`,
  `Read_Characteristic_UUID`) are ported. They drive the receive path in
  stream mode and parse the ring buffer through the injected
  `LastReadPositionHandler`, mirroring the Ada `As_Stream` flow. The parsers
  wait for more bytes when a record is only partially buffered (the Ada code
  would spin in place), and the `Scan_iBeacon` record framing uses a
  self-consistent layout ("OK+DISC" + 66-byte payload, terminated by
  `OK+DISCE`); the Ada constants for this path are internally inconsistent
  and are not reproduced.
- Stream framing helpers live in `src/driver.cpp` (`streamLoop`,
  `streamUuidRecords`, `drainStream`); tests are in `tests/test_streaming.cpp`
  with a scripted stream fixture in `tests/fake_stream.hpp`.
- `tests/` contains a zero-dependency test harness, a scripted `FakeUartPort`,
  and suites covering the response buffer, the wire mappings, and the driver's
  AT framing / parse / error paths.

Known intentional fidelity notes (kept from the Ada source):

- `getBondMode` reads `AT+SHOW?` (the Ada source does this too).
- `setModuleAutoSleep` / `setSaveConnectedMAC` take an inverted boolean, matching
  the Ada `Image (not Value)` behaviour.
- `setPowerPinOutput` / `setConnectPinOutput` answer with `OK+Get:` (not
  `OK+Set:`), matching the Ada `Ok_Get` usage.
- `setPIOCollectionRate` also expects `OK+Get:`, matching the Ada.
- `getPIOOutputStatus` treats `PIO == 1` as the `AT+PIO1?` / `OK+Get:` case and
  other PIOs as `OK+PIO<n>:`.
- `setIBeaconDeployMode` sends `pos+1` (`1` or `2`) like the Ada.
- `getSensorWorkInterval` reads a trailing NUL to decide between the 1- and
  2-digit response forms.
- Ada quirks that this port preserves verbatim are documented in code comments.

Build and test:

    cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build -j2
    ctest --test-dir build --output-on-failure

## Demo

`hm11-demo` drives the driver against a scripted fake UART and prints the
AT bytes on the wire and the parsed results:

    cmake --build build --target hm11-demo
    ./build/examples/hm11-demo/hm11-demo

It acts as the runnable healthcheck for the port.

## Naming

The C++ API uses lower-camelCase (`getRole`, `setAdvertisingInterval`, ...);
Ada names with leading capitals are lower-camel-cased, and the `Ada_Case`
protocol constants stay in the `AT+`/`OK+` wire strings exactly as the module
expects them. Callbacks keep their Ada spelling (`ReceiveHandler`,
`LastReadPositionHandler`).
