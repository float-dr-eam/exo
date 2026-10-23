# BLE parser regression

Compile the production parser and message code with board-only dependencies
stubbed. The tests cover duplicate completed-message replay, split binary
parameters, disconnect reset, oversized input before copying, invalid command
lengths, recovery, and independent parser instances.

From the project root in PowerShell:

```powershell
g++ -std=c++14 -Wall -Wextra -I test/ble_parser/mocks -I src/src -include test/ble_parser/mocks/BleParserTestSupport.h test/ble_parser/test_ble_parser.cpp src/src/BleParser.cpp src/src/BleMessage.cpp -o .pio/test_ble_parser.exe
& .pio/test_ble_parser.exe
```

This verifies application parsing only; it does not simulate HCI scheduling or
prove wireless delivery.

The production command queue has a separate FIFO regression. Test it with and
without the Nano mutex branch (the host stub checks balanced, non-nested locks):

```powershell
g++ -std=c++14 -Wall -Wextra -DARDUINO_ARDUINO_NANO33BLE -I test/ble_parser/mocks -I src/src -include test/ble_parser/mocks/BleQueueTestSupport.h test/ble_parser/test_queue.cpp src/src/BleMessageQueue.cpp src/src/BleMessage.cpp -o .pio/test_ble_queue.exe
& .pio/test_ble_queue.exe
```

The queue retains its previous effective capacity of nine commands. When full,
it rejects the incoming command, logs a cumulative rejection count, and retains
the pending commands in their original FIFO order. `check_for()` retains the
existing `BleMessage::matching()` comparison semantics.
