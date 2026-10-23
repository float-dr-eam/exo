# BLE transport regression

Compile the production hardware-independent transport without a connected board:

```powershell
g++ -std=c++11 -Wall -Wextra -Werror test/ble_transport/test_main.cpp -o .pio/test_ble_transport.exe
& .pio/test_ble_transport.exe
```

Checks cover standard CRC32 compatibility, HS2 framing, 19-byte notifications,
failed writes retaining their offset, CRC-specific ACK gating, lost-block retry,
three-attempt bounds, millis rollover, the 24999-byte maximum payload, and atomic
queueing of real-time and control reply frames. No HCI call or device command is
performed. Real Nano API compatibility is checked by the PlatformIO build;
radio delivery and physical motor operation still require device testing.
