# BLE transport regression

Compile the production hardware-independent transport without a connected board:

```powershell
g++ -std=c++11 -Wall -Wextra -Werror test/ble_transport/test_main.cpp -o .pio/test_ble_transport.exe
& .pio/test_ble_transport.exe
g++ -std=c++14 -Wall -Wextra -Werror -I test/ble_transport/mocks test/ble_transport/test_hci.cpp -o .pio/test_hci.exe
& .pio/test_hci.exe
```

Checks cover standard CRC32 compatibility, HS2 framing, 19-byte notifications,
failed writes retaining their offset, CRC-specific ACK gating, lost-block retry,
three-attempt bounds, millis rollover, the 24999-byte maximum payload, and atomic
queueing of real-time and control reply frames. The first test also exercises
the 350 ms stall latch and acknowledgement priority. The second test feeds
synthetic packets through the vendored HCI parser using a mock transport,
including malformed lengths, fragment assembly and exhausted credits.
Real Nano API compatibility is checked by the PlatformIO build;
radio delivery and physical motor operation still require device testing.
