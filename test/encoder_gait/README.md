# Encoder research regressions

From the repository root, without hardware:

```powershell
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_main.cpp -o .pio/encoder_phase_test.exe
& .pio/encoder_phase_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_dofc.cpp -o .pio/encoder_dofc_test.exe
& .pio/encoder_dofc_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror test/encoder_gait/test_research.cpp -o .pio/encoder_research_test.exe
& .pio/encoder_research_test.exe
g++ -std=c++11 -O2 -Wall -Wextra -Werror -Wno-unused-function -Wno-error=overflow -Itest/encoder_gait/mocks test/encoder_gait/test_configuration.cpp src/src/SideData.cpp src/src/JointData.cpp src/src/MotorData.cpp src/src/ControllerData.cpp -o .pio/encoder_configuration_test.exe
& .pio/encoder_configuration_test.exe
```

The production headers are pure C++ and do not send motor commands. Tests cover
causal periodic phase, stopping/reacquisition, variable time steps, freshness,
reference and sequence boundaries, time rollover, DOFC filtering/delay/activity,
bounded history, theoretical torque limiting and the MIT shadow override with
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
