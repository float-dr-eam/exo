# Qt GUI transport regressions

From repository root, use Python with PySide6, pyqtgraph and bleak installed:

```powershell
python -B test/gui_transport/check_gui_transport.py
python -B test/runtime_diagnostics/check_gui_stream.py
python -B test/motor_feedback/check_gui.py
```

The first script sets `QT_QPA_PLATFORM=offscreen` and uses the current repository's
GUI by default. Nov 19 tests cover Pause/Play without ATT response waits, repeated
and rapid serialized commands, timeout handling when backend cancellation or
disconnect cleanup stalls, expired-session isolation, and the Python 3.10 timeout
fallback selected under a newer interpreter. The other scripts cover archived
CSV replay, parsing, unavailable feedback, stale/recovered streams and disconnect
warnings. No hardware commands are sent. Mock timeout/disconnect warnings are
expected; check the final exit status and OK/PASS results.

No radio timing, peripheral command execution or Windows driver behavior is
validated by these tests. See the Nov 19 report for hardware regression steps.
