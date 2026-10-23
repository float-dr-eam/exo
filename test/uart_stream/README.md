# UART SLIP host regression

The test compiles the production `UARTHandler.cpp` against a serial-port stub.
It covers both asymmetric wire encodings (Nano sends floats; Teensy sends
int16 fixed point), Start Trial command fragmentation, every split boundary,
repeated receive timeouts, split escapes, buffer limits and resynchronization,
short/misaligned frames, coalesced frames, 256 queued bytes, micros rollover,
and sender bounds. It asserts that an empty serial port is never read.

From the repository root in PowerShell:

```powershell
g++ -std=c++11 -O2 -Wall -Wextra -DARDUINO_TEENSY41 -Itest/uart_stream/mocks -include test/uart_stream/mocks/UARTTestSupport.h test/uart_stream/test_uart.cpp src/src/UARTHandler.cpp -o .pio/test_uart_teensy.exe
& .pio/test_uart_teensy.exe
g++ -std=c++11 -O2 -Wall -Wextra -DARDUINO_ARDUINO_NANO33BLE -Itest/uart_stream/mocks -include test/uart_stream/mocks/UARTTestSupport.h test/uart_stream/test_uart.cpp src/src/UARTHandler.cpp -o .pio/test_uart_nano.exe
& .pio/test_uart_nano.exe
```

Run firmware builds separately for the real hardware APIs. These tests verify
the transport implementation; they cannot prove which fault stopped a board
during a particular physical experiment.
