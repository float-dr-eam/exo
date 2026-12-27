# Encoder research regressions

From the repository root, without hardware:

```powershell
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_main.cpp -o .pio/encoder_phase_test.exe
& .pio/encoder_phase_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_angle_phase.cpp -o .pio/encoder_angle_phase_test.exe
& .pio/encoder_angle_phase_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_dofc.cpp -o .pio/encoder_dofc_test.exe
& .pio/encoder_dofc_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_research.cpp -o .pio/encoder_research_test.exe
& .pio/encoder_research_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror -Wno-unused-function -Wno-error=overflow -Itest/encoder_gait/mocks test/encoder_gait/test_configuration.cpp src/src/SideData.cpp src/src/JointData.cpp src/src/MotorData.cpp src/src/ControllerData.cpp -o .pio/encoder_configuration_test.exe
& .pio/encoder_configuration_test.exe
```

For optional sample-by-sample verification of both hips against the December 19
offline prototype, run `python -B test/angle_phase/verify_firmware.py` from the
repository root. This uses the two December 15 walking logs, g++, NumPy, SciPy
and Matplotlib. The synthetic tests above run without these logs.

Compare revision `0387394` with the current production headers using identical 500 Hz
synthetic inputs, optionally adding local USB logs to the replay:

```powershell
python -B test/encoder_gait/compare_replay.py
python -B test/encoder_gait/compare_replay.py logs/device-monitor-261119-215342.log logs/device-monitor-261113-173017.log
```

Results go to `.pio/encoder_gait_compare/metrics.json`. Local log replay uses
paired M65/M33 snapshots, original receive times and epochs, and about 20 Hz
logging cadence. The default counterfactual replay uses gain 0.5 and gearing 1.

The production headers are pure C++ and do not send motor commands. Tests cover
causal periodic phase, stopping/reacquisition, variable time steps, freshness,
reference and sequence boundaries, short-pause memory, control phase and event
deduplication, time rollover, DOFC filtering/delay/activity, bounded stop fade,
500 ms delay at 500 Hz, theoretical torque limiting and the MIT shadow override with
residual and NaN setpoints. Phase 0 is a configured positive-angle maximum,
not heel contact. Periodic input is not proof of walking.

The configuration test links production data classes with a minimal Arduino
string/logger stub. It checks no-FSR request filtering, mixed-side FSR retention,
Step behavior and ID10 parameter registration. Its compile command tolerates the
existing Board.h uint8 LED constant overflow warning; it does not alter that code.

The printed synthetic phase error and lock time describe only the fixed fixture.
They do not validate a worn device, current-to-torque accuracy or hardware stop.
Run Teensy/Nano builds and their hardware acceptance separately. Build/test logs
and binaries belong in `.pio/`; do not add personal historical logs as fixtures.
