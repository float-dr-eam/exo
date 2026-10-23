#include <assert.h>
#include <stdio.h>
// Use explicit test settings instead of the project's Config.h defaults.
#define Config_h
#ifndef RUNTIME_DIAGNOSTICS
#define RUNTIME_DIAGNOSTICS 1
#endif
#include "../../../src/src/RuntimeDiagnostics.h"
uint32_t fake_millis = 321;
FakeSerial Serial;
FakeCrash CrashReport;
int main()
{
    using namespace runtime_diagnostics;
    capture_crash_report();
    #if RUNTIME_DIAGNOSTICS && defined(ARDUINO_TEENSY41)
    assert(CrashReport.captures == 1 && !CrashReport.present);
    assert(detail::crash_buffer().length == 1536);
    capture_crash_report(); assert(CrashReport.captures == 1);
    drain_crash_report(); assert(Serial.writes == 0);
    Serial.connected = true;
    drain_crash_report(); assert(Serial.writes == 0);
    Serial.available = 7;
    drain_crash_report(); assert(Serial.output.size() == 7);
    Serial.available = 4096;
    while (detail::crash_buffer().sent < detail::crash_buffer().length)
        drain_crash_report();
    assert(Serial.output.size() == 1536 && Serial.largest_write <= 64);
    assert(Serial.output.find("[CRASH] report truncated") != std::string::npos);
    Serial.output.clear();
    begin_control_pass(false); stage(Stage::left_side);
    assert(Serial.output.empty());
    begin_control_pass(true); stage(Stage::motor_tx, 65);
    assert(Serial.output.find("stage=16(motor_tx) joint=65") != std::string::npos);
    assert(CrashReport.crumbs[0] == ((16u << 8) | 65u));
    assert(CrashReport.crumbs[1] == fake_millis);
    end_control_pass(); Serial.output.clear();
    stage(Stage::motor_rx, 33); assert(Serial.output.empty());
    begin_control_pass(true); stage(Stage::left_side); assert(Serial.output.empty());
    begin_control_pass(false); stage(Stage::control_complete); end_control_pass();
    begin_control_pass(true); stage(Stage::right_side);
    assert(Serial.output.find("right_side") != std::string::npos);
    end_control_pass(); Serial.connected = false; Serial.output.clear();
    begin_control_pass(false); begin_control_pass(true); stage(Stage::motor_check, 33);
    assert(Serial.output.empty());
    assert(CrashReport.crumbs[0] == ((18u << 8) | 33u));
    puts("PASS: CrashReport retained until USB opens, bounded chunks/truncation and enable-edge FLOW/breadcrumbs");
    #else
    begin_control_pass(true); stage(Stage::motor_check, 33); end_control_pass();
    drain_crash_report();
    assert(CrashReport.captures == 0 && CrashReport.crumbs[0] == 0 && Serial.writes == 0);
    puts("PASS: diagnostics disabled / non-Teensy41 APIs are no-ops");
    #endif
}
