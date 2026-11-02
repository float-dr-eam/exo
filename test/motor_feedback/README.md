# Motor feedback and MIT command regression

Run without connected hardware:

```powershell
g++ -std=c++11 -Wall -Wextra -Werror test/motor_feedback/test_main.cpp -o .pio/motor_feedback_test.exe
./.pio/motor_feedback_test.exe
```

The test decodes packed commands independently to check V3 output torque units
and limits, direction, field ordering, saturation, final zero command, invalid
floating point input, and legacy current encoding. It also checks function 0x29
status filtering, signed feedback, 90 output degrees, ERPM velocity conversion,
synthetic slow rotation, torque estimate freshness, and real-time packets.
The output-state cases also cover explicit disable, pause, inactive trial,
emergency/fault gates, and retrying the final zero command after CAN rejection.
Response diagnostics distinguish never-received, fresh and stale samples;
constant/zero current is not treated as a reason to enable a motor.

Wire position is 0.1 output degree/count for the currently tested AK70 firmware;
it is not multiplied by the internal ratio in the fixtures. ERPM velocity still
uses pole pairs and internal gearing. AK60 keeps the user's output-position
configuration but requires its own physical angle check.

V3 command parameters follow CubeMars' AK Series V3 Driver Software User Manual
(2026-10), table on page 31: AK60-6 KV80 Kt=0.5994 N.m/A, velocity +/-60 rad/s,
torque +/-12 N.m; AK70-9 KV60 Kt=1.0621 N.m/A, velocity +/-30 rad/s, torque
+/-32 N.m. These are protocol ranges, not a claim that a command produces
calibrated external joint torque.

These host tests do not confirm motor ID, wiring, power, physical torque,
firmware feedback encoder selection, or a Bluetooth link.

Position-reference boundary tests (same production header, no Arduino dependency):

```powershell
g++ -std=c++11 -Wall -Wextra -Werror test/motor_feedback/test_position.cpp -o .pio/motor_position_test.exe
./.pio/motor_position_test.exe
```

These cover per-motor reference epochs, enable/reset/gap boundaries, delayed
coordinate jumps, invalid data, timestamp wrap, and retaining large real motion.
They do not establish a physical anatomical zero or a driver's turn-count rules.

The GUI source/CSV check defaults to this repository's `Python_GUI/`:

```powershell
python -B test/motor_feedback/check_gui.py
```

The broader `python -B test/runtime_diagnostics/check_gui_stream.py` includes
these GUI checks and replays the repository's archived CSV, without requiring
a personal `Python_GUI/Saved_Data` file. Neither test connects to hardware.
