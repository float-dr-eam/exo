"""Offscreen BLE parser -> GUI -> CSV checks, with no hardware commands."""
import csv
import io
import logging
import math
import os
from pathlib import Path
import sys
import time

os.environ["QT_QPA_PLATFORM"] = "offscreen"
gui_root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2] / "Python_GUI"
sys.path.insert(0, str(gui_root))
from PySide6 import QtWidgets, QtGui
from services import QtExoDeviceManager
from MainWindow import MainWindow
from utils.torque_telemetry import torque_sources, visible_values

QtExoDeviceManager._setup_logging = lambda self: setattr(self, "logger", logging.getLogger("torque-test"))
QtExoDeviceManager.get_log_file_path = lambda self: "Log file not available"
app = QtWidgets.QApplication([])
font_id = QtGui.QFontDatabase.addApplicationFont("C:/Windows/Fonts/segoeui.ttf")
families = QtGui.QFontDatabase.applicationFontFamilies(font_id)
if families:
    app.setFont(QtGui.QFont(families[0], 10))
window = MainWindow()
window.resize(1250, 850)
window.stack.setCurrentWidget(window.trial_page)
window.show()
window.trial_page.stop_sim()
app.processEvents()
window._param_names = ["Measured Torque (R)", "Desired Torque (R)", "Measured Torque (L)", "Desired Torque (L)",
                       "Gait/100 (R)", "Toe FSR (R)", "Gait/100 (L)", "Toe FSR (L)", "Heel (R)", "Heel (L)"]
window.trial_page.set_channel_labels(window._param_names)
recording = io.StringIO()
window._csv_writer = csv.writer(recording)
seen = []
window.rt_bridge.rtDataUpdated.connect(seen.append)

def feed(values):
    body = "".join(f"{round(value * 100)}n" for value in values)
    window.rt_bridge.feed_bytes(f"S?{len(values)}c{body}".encode())
    app.processEvents()

values = [1.43, 1, -2.0, -1, .2, .3, .4, .5, .6, .7, 12, 2, 1]
feed(values)
assert seen[-1][11:13] == [2, 1]
assert window.trial_page.curve_top_cmd.opts["name"] == "Estimated Torque (R)"
assert window.trial_page.curve_bot_a.opts["name"] == "Measured Torque (L)"
assert window.trial_page.top_cmd_vals[-1] == 1.43
assert window.trial_page.bot_a_vals[-1] == -2.0
assert window.trial_page.top_meas_vals[-1] == 1.0
rows = list(csv.reader(io.StringIO(recording.getvalue())))
assert rows[0][2] == "Torque Feedback (R)"
assert rows[0][-2:] == ["Torque Source (R)", "Torque Source (L)"]
assert rows[1][-2:] == ["current_estimate", "sensor"]
assert len(rows[0]) == len(rows[1]) == 14

values[11:13] = [3, 2]
feed(values)
assert math.isnan(window.trial_page.top_cmd_vals[-1])
assert window.trial_page.curve_top_cmd.opts["name"] == "Torque unavailable (R)"
rows = list(csv.reader(io.StringIO(recording.getvalue())))
assert rows[-1][2] == "nan" and rows[-1][-2:] == ["unavailable", "current_estimate"]
assert rows[0][2] == "Torque Feedback (R)" # Header stays accurate when source changes.

# Switching the plotted block must not rename the FSR channels.
window.trial_page._block_index = 1
window.trial_page._update_labels()
assert window.trial_page.curve_top_cmd.opts["name"] == "Gait/100 (R)"
window.trial_page._block_index = 0
window.trial_page._update_labels()
feed(values[:11])
assert torque_sources(seen[-1]) == (0, 0)
assert window.trial_page.curve_top_cmd.opts["name"] == "Measured Torque (R)"
assert not math.isnan(window.trial_page.top_cmd_vals[-1])
assert torque_sources([0]*11 + [999, math.nan]) == (3, 3)
assert math.isnan(visible_values([0]*11 + [999, math.nan])[2])

count = len(seen)
window.rt_bridge.feed_bytes(b"S?13cnope" + b"n0"*12 + b"n")
assert len(seen) == count
window.rt_bridge.feed_bytes(b"S?99c0n")
assert len(seen) == count

values[0] = 1.0
values[2] = .9
values[11:13] = [2, 2]
feed(values)
assert len(seen) == count + 1
window._telemetry_link_connected = True
window._last_rt_received = time.monotonic() - 3
window._check_telemetry()
assert window._telemetry_is_stale
assert "motor state unconfirmed" in window.trial_page.lbl_telemetry_status.text()
feed(values)
assert not window._telemetry_is_stale
assert window.trial_page.lbl_telemetry_status.text() == "Data: receiving"
warnings = []
QtWidgets.QMessageBox.warning = lambda *args: warnings.append(args[2])
window._show_disconnect_warning()
assert "Motor stop is unconfirmed" in warnings[-1]
assert "Motors have been turned off" not in warnings[-1]
out = Path(__file__).resolve().parents[2] / ".pio" / "gui_estimated_torque_preview.png"
window.grab().save(str(out))
window.rt_bridge._data_rate_timer.stop()
window._csv_writer = None
window.close()
app.processEvents()
print("PASS: RT parser, source/CSV labels, malformed frames, stale data/recovery and accurate disconnect warning")
