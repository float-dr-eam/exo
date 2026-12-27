import sys
import csv
import struct
import time
import os
import logging
import traceback
from datetime import datetime

try:
    from PySide6 import QtCore, QtWidgets, QtGui
except ImportError as e:
    raise SystemExit("PySide6 is required. Install with: pip install PySide6") from e

from pages import (
    ScanWindowQt,
    ActiveTrialPage,
    ActiveTrialSettingsPage,
    ActiveTrialBasicSettingsPage,
    BioFeedbackPage,
)
from services import QtExoDeviceManager, RtBridge
from utils import SettingsManager, UIConfig
from utils.device_errors import parse_device_error
from utils.torque_telemetry import SOURCE_NAMES, torque_sources, visible_values, csv_channel_names


class MainWindow(QtWidgets.QMainWindow):
    _PARAM_UPDATE_REASONS = {
        1: "invalid message",
        2: "side or joint mismatch",
        3: "controller mismatch",
        4: "invalid parameter index",
        5: "value out of bounds",
        6: "value must be an integer",
    }

    def __init__(self):
        super().__init__()
        self.setWindowTitle("OpenExo - Qt")
        # Compact default window size (resizable)
        self.setMinimumSize(776, 400)
        self.resize(776, 400)
        
        # Setup logger for MainWindow
        self.logger = logging.getLogger("OpenExo.MainWindow")
        self.logger.info("Initializing MainWindow...")

        self.stack = QtWidgets.QStackedWidget()
        # Persistent device faults are visible on every page, independently of
        # connection status and temporary parameter-update messages.
        central = QtWidgets.QWidget()
        central_layout = QtWidgets.QVBoxLayout(central)
        central_layout.setContentsMargins(0, 0, 0, 0)
        central_layout.setSpacing(0)
        self.lbl_device_fault = QtWidgets.QLabel()
        self.lbl_device_fault.setTextFormat(QtCore.Qt.PlainText)
        self.lbl_device_fault.setWordWrap(True)
        self.lbl_device_fault.setStyleSheet(
            f"color: {UIConfig.COLOR_WARNING}; background-color: #3A2020; "
            f"font-size: {UIConfig.FONT_SMALL}pt; font-weight: bold; padding: 8px;"
        )
        self.lbl_device_fault.hide()
        self._device_faults = {}
        central_layout.addWidget(self.lbl_device_fault)
        self.lbl_buck_power_status = QtWidgets.QLabel("Buck PGOOD: waiting for BLE telemetry")
        self.lbl_buck_power_status.setWordWrap(True)
        self.lbl_buck_power_status.setToolTip(
            "PGOOD is the LM5164 buck power-good pin. A high level reports good feedback "
            "while the converter is operating; USB-only operation cannot establish battery "
            "status. It is not a battery-voltage measurement or a hardware power cutoff."
        )
        central_layout.addWidget(self.lbl_buck_power_status)
        central_layout.addWidget(self.stack, 1)
        self.setCentralWidget(central)

        # Pages
        self.scan_page = ScanWindowQt()
        self.trial_page = ActiveTrialPage()
        self.settings_page = ActiveTrialSettingsPage()
        self.basic_settings_page = ActiveTrialBasicSettingsPage()
        self.bio_feedback_page = BioFeedbackPage()

        self.stack.addWidget(self.scan_page)
        self.stack.addWidget(self.trial_page)
        self.stack.addWidget(self.settings_page)
        self.stack.addWidget(self.basic_settings_page)
        self.stack.addWidget(self.bio_feedback_page)
#     self.stack.setCurrentWidget(self.trial_page)

        # Simple top bar navigation
        toolbar = self.addToolBar("Nav")
        act_scan = QtGui.QAction("Scan", self)
        act_trial = QtGui.QAction("Active Trial", self)
        act_disc = QtGui.QAction("Disconnect", self)
        toolbar.addAction(act_scan)
        toolbar.addAction(act_trial)
        toolbar.addAction(act_disc)
        act_scan.triggered.connect(self._navigate_to_scan)
        act_trial.triggered.connect(lambda: self.stack.setCurrentWidget(self.trial_page))
        act_disc.triggered.connect(self._on_disconnect)
        # Hide manual navigation to prevent tab-like selection
        toolbar.setVisible(False)

        # When scan page connects, enable trial start
        self.scan_page.btn_start_trial.clicked.connect(self._go_trial)
        self.scan_page.connectRequested.connect(self._on_connect_requested)

        # Services
        self.qt_dev = QtExoDeviceManager(self)
        # Bind scan page scanner to use the Qt device manager for scanning
        try:
            self.scan_page.bind_device_manager(self.qt_dev)
        except Exception as e:
            self.logger.error(f"Failed to bind device manager to scan page: {e}")
            self.logger.debug(traceback.format_exc())
        self.rt_bridge = RtBridge(self)
        # Wire bytes to parser and route RT data to plots
        self.qt_dev.sessionStarting.connect(self.rt_bridge.reset_for_new_ble_session)
        self.qt_dev.disconnected.connect(self.rt_bridge.reset_for_new_ble_session)
        self.qt_dev.dataReceived.connect(self.rt_bridge.feed_bytes)
        self.rt_bridge.handshakeControlRequested.connect(self.qt_dev.write)
        self.rt_bridge.handshakeFailed.connect(self._on_dev_error)
        self.rt_bridge.handshakeStatus.connect(self._on_dev_log)
        self.rt_bridge.rtDataUpdated.connect(self._on_rt_update)
        self.rt_bridge.buckPowerGoodUpdated.connect(self._on_buck_power_good_update)
        self.rt_bridge.handshakeReceived.connect(self._on_handshake)
        self.rt_bridge.parameterNamesReceived.connect(self._on_param_names)
        self.rt_bridge.controllersReceived.connect(self._on_controllers)
        # Receive flattened 2D matrix of controllers and parameters
        self.rt_bridge.controllerMatrixReceived.connect(self._on_controller_matrix)
        self.rt_bridge.controllerValuesReceived.connect(self._on_controller_values)
        self.rt_bridge.paramUpdateAckReceived.connect(self._on_param_update_ack)
        self.rt_bridge.paramReadbackReceived.connect(self._on_param_readback)

        # CSV logging state
        self._csv_file = None
        self._csv_writer = None

        self._csv_header_written = False
        self._param_names = []
        self._t0 = None
        self._csv_path_last = None
        self._mark_counter = 0  # Trial mark counter
        self._csv_preamble = ""  # Preamble for CSV filename
        self._last_rt_received = None
        self._telemetry_link_connected = False
        self._telemetry_is_stale = False
        self._buck_pgood_state = None
        self._buck_pgood_received_at = None
        self._ble_connected_at = None
        self._telemetry_timer = QtCore.QTimer(self)
        self._telemetry_timer.setInterval(1000)
        self._telemetry_timer.timeout.connect(self._check_telemetry)
        self._telemetry_timer.start()
        # Store controller -> params 2D matrix
        self._controller_matrix = []
        # Store controller values by (joint_id, controller_id)
        self._controller_values = {}
        self._pending_param_updates = {}
        self._pending_param_update_seq = 0
        self._readback_required = set()
        self._param_uncertain = False
        self._param_rejected = False
        self.qt_dev.sessionStarting.connect(self._reset_param_session)
        # Device control wiring from ActiveTrialPage
        self.trial_page.deviceStartRequested.connect(self._on_device_start)
        self.trial_page.deviceStopRequested.connect(self._on_device_stop_motors)
        self.trial_page.csvPreambleChanged.connect(self._on_csv_preamble_changed)
        self.trial_page.recalibrateFSRRequested.connect(self._on_recal_fsr)
        self.trial_page.sendPresetFSRRequested.connect(self._on_send_preset_fsr)
        self.trial_page.recalibrateTorqueRequested.connect(self._on_recal_torque)
        self.trial_page.markTrialRequested.connect(self._on_mark)
        self.trial_page.endTrialRequested.connect(self._on_end_trial)
        self.trial_page.saveCsvRequested.connect(self._on_save_csv)
        self.trial_page.updateControllerRequested.connect(self._on_update_controller)
        self.trial_page.bioFeedbackRequested.connect(self._on_bio_feedback)
        self.trial_page.machineLearningRequested.connect(self._on_machine_learning)
        # Update Scan page status from device manager
        self.qt_dev.log.connect(self._on_dev_log)
        self.qt_dev.error.connect(self._on_dev_error)
        self.qt_dev.deviceErrorReceived.connect(self._on_device_fault)
        self.qt_dev.connected.connect(self._on_dev_connected)
        self.qt_dev.disconnected.connect(self._on_dev_disconnected)

        # Settings page wiring
        self.settings_page.applyRequested.connect(self._on_apply_settings)
        self.settings_page.cancelRequested.connect(lambda: self.stack.setCurrentWidget(self.trial_page))
        self.basic_settings_page.applyRequested.connect(self._on_apply_settings)
        self.basic_settings_page.cancelRequested.connect(lambda: self.stack.setCurrentWidget(self.trial_page))
        self.bio_feedback_page.backRequested.connect(self._on_bio_feedback_back)
        self.bio_feedback_page.deviceStartRequested.connect(self._on_device_start)
        self.bio_feedback_page.deviceStopRequested.connect(self._on_device_stop_motors)
        self.bio_feedback_page.recalibrateFSRRequested.connect(self._on_recal_fsr)
        self.bio_feedback_page.markTrialRequested.connect(self._on_mark)
        
        log_path = self.qt_dev.get_log_file_path()
        if log_path and log_path != "Log file not available":
            self.logger.info("Device manager log file: %s", log_path)

    def resizeEvent(self, event):
        super().resizeEvent(event)

    def _go_trial(self):
        if not self.rt_bridge.metadata_ready:
            self._on_dev_error("Controller metadata has not been verified")
            return
        self._last_rt_received = time.monotonic()
        self._telemetry_is_stale = False
        self.trial_page.set_telemetry_status("Data: waiting")
        self.stack.setCurrentWidget(self.trial_page)
        # Stop simulation so live data drives plots if available
        self.trial_page.stop_sim()
        # Clear old plot data
        try:
            self.trial_page.clear_plots()
        except Exception as e:
            self.logger.error(f"Failed to clear plots: {e}")
            self.logger.debug(traceback.format_exc())
        # Reset data rate monitoring
        try:
            self.rt_bridge.reset_monitoring()
        except Exception as e:
            self.logger.error(f"Failed to reset monitoring: {e}")
            self.logger.debug(traceback.format_exc())
        # Ensure CSV logging is started automatically with timestamped filename
        try:
            if self._csv_file is None:
                self._start_csv_auto()
        except Exception as e:
            self.logger.error(f"Failed to start CSV logging: {e}")
            self.logger.debug(traceback.format_exc())
        # Begin trial sequence (E -> L -> R + thresholds) to ensure FSRs stream
        try:
            self.qt_dev.beginTrial()
        except Exception as e:
            self.logger.error(f"Failed to begin trial: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(str)
    def _on_connect_requested(self, mac: str):
        # Start BLE connection via Qt device manager
        self._device_faults.clear()
        self.lbl_device_fault.clear()
        self.lbl_device_fault.hide()
        self.qt_dev.set_mac(mac)
        self.qt_dev.connect()

    @QtCore.Slot(list)
    def _on_rt_update(self, values):
        # Map first four channels to two plots
        try:
            page = self.trial_page
            self._last_rt_received = time.monotonic()
            if self._telemetry_is_stale:
                self.logger.info("Real-time telemetry resumed")
            self._telemetry_is_stale = False
            page.set_telemetry_status("Data: receiving")
            sources = torque_sources(values)
            values = visible_values(values)
            page.set_torque_sources(sources)
            page.apply_values(values)
            try:
                if self.stack.currentWidget() == self.bio_feedback_page:
                    self.bio_feedback_page.apply_values(values)
            except Exception as e:
                self.logger.error(f"Failed to apply values to bio feedback page: {e}")
                self.logger.debug(traceback.format_exc())
            # CSV logging
            if self._csv_writer is not None:
                if not self._csv_header_written:
                    header = ["epoch", "mark"]
                    header.extend(csv_channel_names(self._param_names, values))
                    header.extend(["Torque Source (R)", "Torque Source (L)"])
                    try:
                        self._csv_writer.writerow(header)
                        self._csv_header_written = True
                        if self._t0 is None:
                            self._t0 = time.time()
                    except Exception as e:
                        self.logger.error(f"Failed to write CSV header: {e}")
                        self.logger.debug(traceback.format_exc())
                # Write row - only include first 10 data values
                epoch_time = time.time()
                data_values = values[:10] if len(values) > 10 else values
                row = [f"{epoch_time:.6f}", str(self._mark_counter)] + [f"{v:.6f}" for v in data_values]
                row.extend(SOURCE_NAMES[source] for source in sources)
                try:
                    self._csv_writer.writerow(row)
                except Exception as e:
                    self.logger.error(f"Failed to write CSV row: {e}")
                    self.logger.debug(traceback.format_exc())
            
            # Update battery level (assuming it's in the data somewhere)
            try:
                if len(values) > 10:
                    battery_voltage = values[10]  # Battery is typically at index 10
                    self.trial_page.update_battery_level(battery_voltage)
            except Exception as e:
                self.logger.error(f"Failed to update battery level: {e}")
                self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to process RT update: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _check_telemetry(self):
        now = time.monotonic()
        if not self._telemetry_link_connected:
            self._render_buck_power_status()
            return
        if self._buck_pgood_received_at is None:
            self._render_buck_power_status(no_telemetry=(
                self._ble_connected_at is not None and now - self._ble_connected_at >= 6.0
            ))
        else:
            self._render_buck_power_status(stale=now - self._buck_pgood_received_at >= 6.0)
        if self._csv_writer is None or self._last_rt_received is None:
            return
        age = time.monotonic() - self._last_rt_received
        if age >= 2.0:
            self.trial_page.set_telemetry_status(f"No data for {age:.0f} s; motor state unconfirmed", stale=True)
            if not self._telemetry_is_stale:
                self.logger.warning("Real-time telemetry silent for %.1f s while BLE is still marked connected; motor stop is unconfirmed", age)
            self._telemetry_is_stale = True

    @QtCore.Slot(int)
    def _on_buck_power_good_update(self, status: int):
        if status not in (0, 1, 2):
            self.logger.warning("Ignoring invalid buck PGOOD status from bridge: %s", status)
            return
        self._buck_pgood_state = status
        self._buck_pgood_received_at = time.monotonic()
        self._render_buck_power_status()

    def _render_buck_power_status(self, stale: bool = False, no_telemetry: bool = False):
        if not self._telemetry_link_connected:
            text = "Buck PGOOD: unknown — BLE disconnected"
            color = UIConfig.COLOR_LABEL
        elif no_telemetry:
            text = "Buck PGOOD: no data — confirm firmware and PGOOD wiring"
            color = UIConfig.COLOR_PARAM_REJECT
        elif stale:
            last_state = {
                0: "LOW",
                1: "OK",
                2: "unknown",
            }.get(self._buck_pgood_state, "unknown")
            text = f"Buck PGOOD: stale — last reported {last_state}"
            color = UIConfig.COLOR_PARAM_REJECT
        elif self._buck_pgood_state == 0:
            text = "Buck PGOOD LOW — output power-good not reported"
            color = UIConfig.COLOR_WARNING
        elif self._buck_pgood_state == 1:
            text = "Buck PGOOD HIGH — output power-good reported"
            color = UIConfig.COLOR_SUCCESS
        elif self._buck_pgood_state == 2:
            text = "Buck PGOOD: initializing / unknown"
            color = UIConfig.COLOR_LABEL
        else:
            text = "Buck PGOOD: waiting for BLE telemetry"
            color = UIConfig.COLOR_LABEL
        self.lbl_buck_power_status.setText(text)
        self.lbl_buck_power_status.setStyleSheet(f"font-weight: bold; color: {color};")

    @QtCore.Slot(str)
    def _on_handshake(self, payload: str):
        # Validation may finish before the connected signal is delivered.
        self.scan_page.btn_calibrate_torque.setEnabled(self.rt_bridge.metadata_ready)
        self.scan_page.btn_start_trial.setEnabled(False)
        try:
            self.logger.info("Handshake payload received")
        except Exception as e:
            self.logger.error(f"Failed to log handshake: {e}")
            self.logger.debug(traceback.format_exc())
        try:
            self.scan_page.status.setText("Handshake received; controller parameters incoming…")
        except Exception as e:
            self.logger.error(f"Failed to update status text for handshake: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(list)
    def _on_param_names(self, names):
        # RtBridge publishes names only after validating the complete handshake.
        try:
            self.logger.info(f"Received {len(names)} parameter names")
            self.scan_page.status.setText(f"Received {len(names)} verified parameter names")
        except Exception as e:
            self.logger.error(f"Failed to update status for param names: {e}")
            self.logger.debug(traceback.format_exc())
        # Store for CSV header
        try:
            self._param_names = list(names)
        except Exception as e:
            self.logger.error(f"Failed to store param names: {e}")
            self.logger.debug(traceback.format_exc())
            self._param_names = []
        try:
            self.trial_page.set_channel_labels(self._param_names)
        except Exception as e:
            self.logger.error(f"Failed to set channel labels: {e}")
            self.logger.debug(traceback.format_exc())
        # RtBridge sends @CRC only after every metadata row is published.

    @QtCore.Slot(list, list)
    def _on_controllers(self, controllers, controller_params):
        # After receiving controllers/params (!… !END), send ACK and optionally start streaming
        try:
            self.logger.info(f"Received {len(controllers)} controllers")
            self.scan_page.status.setText(f"Received {len(controllers)} controllers; sending ACK…")
        except Exception as e:
            self.logger.error(f"Failed to update status for controllers: {e}")
            self.logger.debug(traceback.format_exc())
        try:
            self.qt_dev.write(b'$')
        except Exception as e:
            self.logger.error(f"Failed to send ACK for controllers: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(list)
    def _on_controller_matrix(self, matrix):
        # Save the 2D [ [controller, p1, p2], ... ] structure in memory
        try:
            self._controller_matrix = list(matrix)
            self.logger.info(f"Received controller matrix with {len(self._controller_matrix)} entries")
        except Exception as e:
            self.logger.error(f"Failed to store controller matrix: {e}")
            self.logger.debug(traceback.format_exc())
            self._controller_matrix = []
        has_matrix = bool(self._controller_matrix)
        try:
            self.settings_page.set_controller_matrix(self._controller_matrix if has_matrix else [])
        except Exception as e:
            self.logger.error(f"Failed to set controller matrix in settings page: {e}")
            self.logger.debug(traceback.format_exc())
        # Update Controller button is always enabled
        # If no matrix, it will show the legacy basic settings page
        try:
            self.trial_page.set_update_controller_enabled(True)
        except Exception as e:
            self.logger.error(f"Failed to enable update controller button: {e}")
            self.logger.debug(traceback.format_exc())

    def _normalized_controller_values(self, overlay: dict) -> dict:
        """
        Build a full value DB aligned to _controller_matrix: one entry per (joint_id, controller_id)
        with list length matching the parameter name count (row[4:]). Missing overlay entries pad with "0";
        excess overlay values are truncated.
        """
        out: dict = {}
        overlay = overlay or {}
        try:
            for row in self._controller_matrix:
                if len(row) < 4:
                    continue
                jid, cid = str(row[1]), str(row[3])
                key = (jid, cid)
                n_params = max(0, len(row) - 4)
                raw = overlay.get(key, [])
                vals = [str(v) for v in raw]
                if len(vals) < n_params:
                    vals.extend(["0"] * (n_params - len(vals)))
                elif len(vals) > n_params:
                    vals = vals[:n_params]
                out[key] = vals
        except Exception as e:
            self.logger.error(f"Failed to normalize controller values: {e}")
            self.logger.debug(traceback.format_exc())
        return out

    @QtCore.Slot(list)
    def _on_controller_values(self, rows):
        try:
            overlay = {}
            for row in rows:
                if len(row) >= 2:
                    key = (str(row[0]), str(row[1]))
                    overlay[key] = [str(v) for v in row[2:]]
            if self._controller_matrix:
                self._controller_values = self._normalized_controller_values(overlay)
            else:
                self._controller_values = {k: list(v) for k, v in overlay.items()}
            self.settings_page.set_controller_values(self._controller_values)
            self.logger.info(
                f"Controller value DB from device: {len(overlay)} raw keys, "
                f"{len(self._controller_values)} entries after matrix alignment"
            )
        except Exception as e:
            self.logger.error(f"Failed to store controller value DB: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _reset_param_session(self):
        self._pending_param_updates.clear()
        self._readback_required.clear()
        self._param_uncertain = False
        self._param_rejected = False

    def _control_request_blocker(self):
        if not self._telemetry_link_connected or not self.rt_bridge.metadata_ready:
            return "Wait for a verified connection."
        if self._param_uncertain:
            return "Parameter state unknown. Reconnect and verify both joints."
        if self._pending_param_updates:
            return "Waiting for parameter acknowledgements."
        if self._csv_writer is not None and (self._last_rt_received is None or
                time.monotonic() - self._last_rt_received >= 2.0):
            return "No live data. Check the link and motor state."
        return None

    def _queue_pending_param_updates(self, updates):
        for joint_id, controller_id, param_index, value in updates:
            key = (str(joint_id), str(controller_id), int(param_index))
            self._pending_param_update_seq += 1
            record = {
                "token": self._pending_param_update_seq,
                "value": value,
            }
            self._pending_param_updates.setdefault(key, []).append(record)
            # 正常回执约几十毫秒。只对仍待确认的关节回查，5 秒总超时不变。
            for delay in (800, 2400):
                QtCore.QTimer.singleShot(
                    delay, lambda key=key, token=record["token"]: self._query_pending_parameter(key, token)
                )
            QtCore.QTimer.singleShot(
                5000,
                lambda key=key, token=record["token"]: self._on_param_update_timeout(key, token),
            )

    def _query_pending_parameter(self, key, token):
        pending = self._pending_param_updates.get(key)
        if not pending or pending[0]["token"] != token or not self._telemetry_link_connected:
            return
        pending[0]["queried"] = True
        self.logger.info("Reading pending parameter: key=%s tag=%s", key, token & 0xffff)
        if not self._param_rejected and not self._param_uncertain:
            self._show_param_update_status(f"Checking joint {key[0]} on the controller. Write not repeated.", warning=False)
        self.qt_dev.readControllerParameter(*key, token)

    @QtCore.Slot(bytes)
    def _on_param_readback(self, payload):
        if len(payload) != 9:
            return
        joint, controller, index, tag, raw = struct.unpack("<BBBH4s", payload)
        key = (str(joint), str(controller), index)
        pending = self._pending_param_updates.get(key)
        if not pending or not pending[0].get("queried") or (pending[0]["token"] & 0xffff) != tag:
            self.logger.warning("Ignoring stale parameter readback: key=%s tag=%s", key, tag)
            return
        # 以 Teensy 保存的 float32 逐字节核对，不能拿 GUI 显示的两位小数作比较。
        if struct.pack("<f", pending[0]["value"]) != raw:
            self.logger.warning("Parameter readback mismatch: key=%s actual=%s expected=%s",
                                key, struct.unpack("<f", raw)[0], pending[0]["value"])
            return
        self._readback_required.add(key)
        self.logger.info("Parameter verified by readback: key=%s tag=%s", key, tag)
        self._on_param_update_ack(dict(joint_id=joint, controller_id=controller,
                                       param_index=index, accepted=True, readback=True))

    def _pop_pending_param_update(self, key):
        records = self._pending_param_updates.get(key, [])
        if not records:
            return None
        record = records.pop(0)
        if records:
            self._pending_param_updates[key] = records
        else:
            self._pending_param_updates.pop(key, None)
        return record

    def _remove_pending_param_update(self, key, token):
        records = self._pending_param_updates.get(key, [])
        for idx, record in enumerate(records):
            if record.get("token") == token:
                removed = records.pop(idx)
                if records:
                    self._pending_param_updates[key] = records
                else:
                    self._pending_param_updates.pop(key, None)
                return removed
        return None

    def _update_controller_value_cache(self, joint_id, controller_id, param_index, value):
        key = (str(joint_id), str(controller_id))
        values = list(self._controller_values.get(key, []))
        while len(values) <= int(param_index):
            values.append("0")
        values[int(param_index)] = str(value)
        self._controller_values[key] = values
        self.settings_page.set_controller_values(self._controller_values)

    def _show_param_update_status(self, message: str, warning: bool = True):
        try:
            self.trial_page.set_param_update_status(message, warning=warning)
        except Exception as e:
            self.logger.error(f"Failed to update trial parameter status: {e}")
            self.logger.debug(traceback.format_exc())
        for page_name, page in (
            ("settings", self.settings_page),
            ("basic settings", self.basic_settings_page),
        ):
            try:
                page.set_param_update_status(message, warning=warning)
            except Exception as e:
                self.logger.error(f"Failed to update {page_name} parameter status: {e}")
                self.logger.debug(traceback.format_exc())
        if warning:
            try:
                self.scan_page.status.setText(message)
            except Exception as e:
                self.logger.error(f"Failed to update scan parameter status: {e}")
                self.logger.debug(traceback.format_exc())

    def _param_rejection_text(self, reason: int) -> str:
        return self._PARAM_UPDATE_REASONS.get(int(reason), f"reason {reason}")

    @QtCore.Slot(dict)
    def _on_param_update_ack(self, ack: dict):
        try:
            joint_id = str(ack.get("joint_id"))
            controller_id = str(ack.get("controller_id"))
            param_index = int(ack.get("param_index"))
            accepted = bool(ack.get("accepted"))
            reason = int(ack.get("reason", 0))
            key = (joint_id, controller_id, param_index)
            # 普通回执没有序号。回查补确认后，该参数本次连接内的后续写入也必须核对读回值。
            if accepted and key in self._readback_required and not ack.get("readback"):
                self.logger.info("Waiting for tagged readback instead of unnumbered ack: %s", key)
                return
            record = self._pop_pending_param_update(key)
            if record is None:
                self.logger.warning("Ignoring unmatched parameter ack: %s", key)
                return

            if accepted:
                self._update_controller_value_cache(joint_id, controller_id, param_index, record["value"])
                if not self._param_uncertain and not self._param_rejected:
                    remaining = len(self._pending_param_updates)
                    status = (f"Joint {joint_id} confirmed. Waiting for {remaining} more."
                              if remaining else "All requested parameters confirmed.")
                    self._show_param_update_status(status, warning=False)
                self.logger.info(
                    "Parameter update accepted: joint=%s controller=%s index=%s",
                    joint_id,
                    controller_id,
                    param_index,
                )
                return

            self._param_rejected = True
            reason_text = self._param_rejection_text(reason)
            self.logger.warning(
                "Parameter update rejected: joint=%s controller=%s index=%s reason=%s",
                joint_id,
                controller_id,
                param_index,
                reason_text,
            )
            self._show_param_update_status(f"Joint {joint_id} rejected: {reason_text}. Check both joints.", warning=True)
        except Exception as e:
            self.logger.error(f"Failed to handle parameter update ack: {e}")
            self.logger.debug(traceback.format_exc())

    def _on_param_update_timeout(self, key, token):
        record = self._remove_pending_param_update(key, token)
        if record is None:
            return
        joint_id, controller_id, param_index = key
        self.logger.warning(
            "Parameter update timed out waiting for ack: joint=%s controller=%s index=%s",
            joint_id,
            controller_id,
            param_index,
        )
        # 回执不带请求序号。超时后不在本连接重发，防止旧回执被当成下一次改参成功。
        self._param_uncertain = True
        self._show_param_update_status(f"Joint {joint_id} unconfirmed. Reconnect and verify both joints.", warning=True)

    @QtCore.Slot()
    def _on_device_start(self):
        blocker = self._control_request_blocker()
        if blocker or self._param_rejected:
            self.trial_page.is_paused = True
            self.trial_page.btn_pause_play.setText("Play")
            self._show_param_update_status("Play not sent. " + (blocker or "Verify rejected parameters."), warning=True)
            return
        # Resume motors (play functionality) - just turn motors back on
        try:
            self.logger.info("Turning motors ON")
            self.qt_dev.motorOn()
        except Exception as e:
            self.logger.error(f"Failed to turn motors on: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_device_stop_motors(self):
        # Turn off motors (pause functionality)
        try:
            self.logger.info("Turning motors OFF")
            self.qt_dev.motorOff()
        except Exception as e:
            self.logger.error(f"Failed to turn motors off: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(str)
    def _on_csv_preamble_changed(self, preamble: str):
        """Update CSV filename preamble."""
        self._csv_preamble = preamble
        self.logger.info(f"CSV preamble set to: {preamble}")
         # If we're currently logging, roll over immediately (no popup)
        if self._csv_file is not None:
            try:
                self._csv_file.flush()
                self._csv_file.close()
            except Exception as e:
                self.logger.error(f"Failed to close CSV file during preamble change: {e}")
                self.logger.debug(traceback.format_exc())

            # reset state (same reset you already do in _on_save_csv)
            self._csv_file = None
            self._csv_writer = None
            self._csv_header_written = False
            self._t0 = None
            self._csv_path_last = None

            # start a new CSV using the new prefix
            self._start_csv_auto()

            # optional: show a non-blocking confirmation somewhere
            try:
                self.trial_page.set_status_text(f"CSV prefix set. New file started: {self._csv_path_last}")
            except Exception as e:
                self.logger.error(f"Failed to update status text after preamble change: {e}")
                self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_recal_fsr(self):
        try:
            self.logger.info("Calibrating FSRs")
            self.qt_dev.calibrateFSRs()
        except Exception as e:
            self.logger.error(f"Failed to calibrate FSRs: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_send_preset_fsr(self):
        try:
            self.logger.info("Sending preset FSR values")
            self.qt_dev.sendPresetFsrValues()
        except Exception as e:
            self.logger.error(f"Failed to send preset FSR values: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_recal_torque(self):
        try:
            self.logger.info("Calibrating torque")
            self.qt_dev.calibrateTorque()
        except Exception as e:
            self.logger.error(f"Failed to calibrate torque: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_mark(self):
        # Increment trial mark counter
        self._mark_counter += 1
        self.logger.info(f"Trial marked: {self._mark_counter}")
        try:
            self.scan_page.status.setText(f"Trial marked: {self._mark_counter}")
        except Exception as e:
            self.logger.error(f"Failed to update scan page status for mark: {e}")
            self.logger.debug(traceback.format_exc())
        try:
            self.trial_page.update_mark_count(self._mark_counter)
        except Exception as e:
            self.logger.error(f"Failed to update trial page mark count: {e}")
            self.logger.debug(traceback.format_exc())
        try:
            self.bio_feedback_page.update_mark_count(self._mark_counter)
        except Exception as e:
            self.logger.error(f"Failed to update bio feedback page mark count: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_end_trial(self):
        try:
            self._destroy_controller_db()
            self.logger.info("Ending trial...")
            # Print trial summary diagnostics
            try:
                self.rt_bridge.print_trial_summary()
            except Exception as e:
                self.logger.error(f"Failed to print trial summary: {e}")
                self.logger.debug(traceback.format_exc())
            
            # Send stop trial and motor off commands immediately
            try:
                self.qt_dev.write(b'G')  # Stop trial
                self.qt_dev.write(b'w')  # Motor off - CRITICAL SAFETY COMMAND
                # Reset Nano/Teensy so next reconnect starts from clean firmware state.
                self.qt_dev.write(b'Z')  # Firmware system reset command
                self.logger.info("Sent stop trial, motor off, and reset commands")
            except Exception as e:
                self.logger.error(f"CRITICAL: Failed to send stop/motor off commands: {e}")
                self.logger.debug(traceback.format_exc())
            
            # Reset scan page buttons immediately
            self.scan_page.btn_start_trial.setEnabled(False)
            self.scan_page.btn_calibrate_torque.setEnabled(False)
            self.scan_page.btn_save_connect.setEnabled(False)
            
            # Clear trial page plots
            try:
                self.trial_page.clear_plots()
            except Exception as e:
                self.logger.error(f"Failed to clear trial page plots: {e}")
                self.logger.debug(traceback.format_exc())
            
            # Navigate to scan page immediately
            self.stack.setCurrentWidget(self.scan_page)
            
            # Wait 200ms to ensure motor off command is sent before disconnecting
            QtCore.QTimer.singleShot(200, self.qt_dev.disconnect)
            
            # Stop CSV if running
            if self._csv_file is not None:
                try:
                    self._csv_file.flush(); self._csv_file.close()
                    self.logger.info(f"CSV file closed: {self._csv_path_last}")
                except Exception as e:
                    self.logger.error(f"Failed to close CSV file: {e}")
                    self.logger.debug(traceback.format_exc())
                self._csv_file = None
                self._csv_writer = None
                self._csv_header_written = False
                self._t0 = None
                self._mark_counter = 0  # Reset mark counter
                try:
                    if self._csv_path_last:
                        self.scan_page.status.setText(f"Trial ended. CSV saved: {self._csv_path_last}")
                except Exception as e:
                    self.logger.error(f"Failed to update status text after trial end: {e}")
                    self.logger.debug(traceback.format_exc())
                try:
                    self.trial_page.update_mark_count(0)
                except Exception as e:
                    self.logger.error(f"Failed to reset mark count: {e}")
                    self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to end trial: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_disconnect(self):
        self.rt_bridge.reset_for_new_ble_session()
        try:
            self._destroy_controller_db()
            self.logger.info("Manual disconnect requested")
            # Disconnect immediately (non-blocking, no popup)
            self.qt_dev.disconnect()
            
            # Navigate to scan page immediately
            self.stack.setCurrentWidget(self.scan_page)
            # Stop CSV if running
            if self._csv_file is not None:
                try:
                    self._csv_file.flush(); self._csv_file.close()
                    self.logger.info(f"CSV file closed on disconnect: {self._csv_path_last}")
                except Exception as e:
                    self.logger.error(f"Failed to close CSV on disconnect: {e}")
                    self.logger.debug(traceback.format_exc())
                self._csv_file = None
                self._csv_writer = None
                self._csv_header_written = False
                self._t0 = None
                self._mark_counter = 0  # Reset mark counter
                try:
                    if self._csv_path_last:
                        self.scan_page.status.setText(f"Disconnected. CSV saved: {self._csv_path_last}")
                except Exception as e:
                    self.logger.error(f"Failed to update status on disconnect: {e}")
                    self.logger.debug(traceback.format_exc())
                try:
                    self.trial_page.update_mark_count(0)
                except Exception as e:
                    self.logger.error(f"Failed to reset mark count on disconnect: {e}")
                    self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to disconnect: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _navigate_to_scan(self):
        try:
            self._on_disconnect()
        except Exception as e:
            self.logger.error(f"Failed during navigate to scan: {e}")
            self.logger.debug(traceback.format_exc())
        self.stack.setCurrentWidget(self.scan_page)

    @QtCore.Slot()
    def _on_save_csv(self):
        """Save current CSV file and immediately start a new one."""
        try:
            saved_path = None
            # Close current CSV if open
            if self._csv_file is not None:
                self.logger.info("Saving current CSV and starting new one")
                try:
                    self._csv_file.flush()
                    self._csv_file.close()
                    saved_path = self._csv_path_last
                    self.logger.info(f"CSV saved: {saved_path}")
                except Exception as e:
                    self.logger.error(f"Failed to save CSV: {e}")
                    self.logger.debug(traceback.format_exc())
                self._csv_file = None
                self._csv_writer = None
                self._csv_header_written = False
                self._t0 = None
                self._csv_path_last = None
            
            # Start a new CSV file immediately
            self._start_csv_auto()
            
            # Show confirmation banner
            try:
                if saved_path:
                    save_dir = os.path.dirname(saved_path)
                    filename = os.path.basename(saved_path)
                    msg = f"✓ CSV saved: {filename}\nDirectory: {save_dir}"
                    self.scan_page.status.setText(msg)
                    # Also show a message box for better visibility
                    QtWidgets.QMessageBox.information(
                        self,
                        "CSV Saved",
                        f"CSV file saved successfully:\n{filename}\n\nLocation: {save_dir}"
                    )
                else:
                    self.scan_page.status.setText("New CSV logging started")
            except Exception as e:
                self.logger.error(f"Failed to show CSV save confirmation: {e}")
                self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed in _on_save_csv: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_update_controller(self):
        # Choose page based on whether we have controller metadata (handshake + matrix)
        has_matrix = bool(self._controller_matrix)
        self.logger.info(f"Update controller requested, has_matrix={has_matrix}")
        if has_matrix:
            try:
                self.settings_page.set_controller_matrix(self._controller_matrix)
            except Exception as e:
                self.logger.error(f"Failed to set controller matrix in settings: {e}")
                self.logger.debug(traceback.format_exc())
            self.stack.setCurrentWidget(self.settings_page)
        else:
            self.stack.setCurrentWidget(self.basic_settings_page)

    @QtCore.Slot()
    def _on_bio_feedback(self):
        self.logger.info("Navigating to bio feedback page")
        try:
            self.bio_feedback_page.start_plotting()
        except Exception as e:
            self.logger.error(f"Failed to start plotting on bio feedback page: {e}")
            self.logger.debug(traceback.format_exc())
        self.stack.setCurrentWidget(self.bio_feedback_page)

    def _on_bio_feedback_back(self):
        self.logger.info("Navigating back from bio feedback page")
        try:
            self.bio_feedback_page.stop_plotting()
        except Exception as e:
            self.logger.error(f"Failed to stop plotting on bio feedback page: {e}")
            self.logger.debug(traceback.format_exc())
        self.stack.setCurrentWidget(self.trial_page)

    @QtCore.Slot()
    def _on_machine_learning(self):
        # Placeholder hook
        pass

    @QtCore.Slot(list)
    def _on_apply_settings(self, payload):
        # payload: [isBilateral, joint, controller, parameter, value]
        blocker = self._control_request_blocker()
        if blocker:
            self.logger.warning("Parameter request blocked: %s", blocker)
            self._show_param_update_status("Update not sent. " + blocker, warning=True)
            return
        self.logger.info(f"Applying settings: {payload}")
        try:
            updates = QtExoDeviceManager.build_parameter_updates(payload)
            self._param_rejected = False
            self._queue_pending_param_updates(updates)
            self._show_param_update_status("Waiting for device acknowledgement.", warning=False)
        except Exception as e:
            self.logger.error(f"Invalid parameter update request: {e}")
            self.logger.debug(traceback.format_exc())
            self._show_param_update_status(f"Controller update not sent: {e}", warning=True)
            return

        try:
            self.qt_dev.updateTorqueValues(payload)
        except Exception as e:
            self.logger.error(f"Failed to update torque values: {e}")
            self.logger.debug(traceback.format_exc())
        # Return to trial page
        try:
            self.stack.setCurrentWidget(self.trial_page)
        except Exception as e:
            self.logger.error(f"Failed to navigate to trial page after settings: {e}")
            self.logger.debug(traceback.format_exc())

    def _clear_ble_prefs_on_new_connection(self):
        """Purge saved Update-Controller prefs and in-memory selections for a new link.

        Does **not** clear ``_controller_matrix`` / ``_controller_values``. Handshake
        payloads can be processed before the ``connected`` slot runs; wiping the matrix
        here leaves ``has_matrix`` false and forces Basic settings forever.
        """
        try:
            SettingsManager.purge_ble_device_controller_prefs()
        except Exception as e:
            self.logger.error(f"Failed to purge saved controller prefs: {e}")
            self.logger.debug(traceback.format_exc())
        try:
            self.settings_page.clear_device_session_preferences()
            self.basic_settings_page.clear_device_session_preferences()
        except Exception as e:
            self.logger.error(f"Failed to reset settings page device prefs: {e}")
            self.logger.debug(traceback.format_exc())

    def _destroy_controller_db(self):
        self._clear_ble_prefs_on_new_connection()
        try:
            self._controller_matrix = []
            self._controller_values = {}
            self.settings_page.set_controller_matrix([])
            self.settings_page.set_controller_values({})
        except Exception as e:
            self.logger.error(f"Failed to destroy controller DB: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(str)
    def _on_dev_log(self, msg: str):
        try:
            self.scan_page.status.setText(msg)
        except Exception as e:
            self.logger.error(f"Failed to update scan page status: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(str)
    def _on_device_fault(self, payload: str):
        try:
            fault = parse_device_error(payload)
        except ValueError as ex:
            self.logger.warning("Malformed device error notification %r: %s", payload, ex)
            return

        if fault.code == 0:
            # 0:0 is the firmware's system-wide no-error notification.
            if fault.joint_id == 0:
                changed = bool(self._device_faults)
                self._device_faults.clear()
            else:
                changed = self._device_faults.pop(fault.joint_id, None) is not None
            if changed:
                self.logger.info("Device fault cleared: %s", fault.message)
        else:
            if self._device_faults.get(fault.joint_id) == fault:
                return
            self._device_faults[fault.joint_id] = fault
            self.logger.error("Device fault: %s", fault.message)

        text = "\n".join(
            f"Device fault: {item.message}"
            for _, item in sorted(self._device_faults.items())
        )
        self.lbl_device_fault.setText(text)
        self.lbl_device_fault.setVisible(bool(text))

    @QtCore.Slot(str)
    def _on_dev_error(self, msg: str):
        self.logger.error(f"Device error: {msg}")
        try:
            self.scan_page.status.setText(f"Connection failed: {msg}")
            has_manual_selection = bool(self.scan_page.list_devices.selectedItems())
            self.scan_page.btn_save_connect.setEnabled(has_manual_selection)
            self.scan_page.btn_start_trial.setEnabled(False)
            try:
                self.scan_page.btn_calibrate_torque.setEnabled(False)
            except Exception as e:
                self.logger.error(f"Failed to disable calibrate torque button: {e}")
                self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to handle device error UI update: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot(str, str)
    def _on_dev_connected(self, name: str, addr: str):
        self._telemetry_link_connected = True
        self._ble_connected_at = time.monotonic()
        self._buck_pgood_state = None
        self._buck_pgood_received_at = None
        self._render_buck_power_status()
        self.logger.info(f"Device connected: {name} {addr}")
        # Clear stale **saved** prefs only; do not wipe handshake matrix (handshake can
        # arrive before this slot — _destroy_controller_db would erase it → Basic-only UI).
        try:
            self._clear_ble_prefs_on_new_connection()
        except Exception as e:
            self.logger.error(f"Failed to clear BLE prefs on connect: {e}")
            self.logger.debug(traceback.format_exc())
        # sessionStarting resets the parser before notifications are enabled.
        # Keep Update Controller enabled. The old "disable until handshake" logic raced BLE:
        # handshake + matrix can arrive before this slot runs, then we wiped state and left
        # the button stuck disabled. Basic vs full settings still chosen in _on_update_controller.
        try:
            self.trial_page.set_update_controller_enabled(True)
            QtCore.QTimer.singleShot(
                0,
                lambda: self.trial_page.set_update_controller_enabled(True),
            )
        except Exception as e:
            self.logger.error(f"Failed to enable Update Controller after connect: {e}")
            self.logger.debug(traceback.format_exc())
        try:
            self.scan_page.status.setText(f"Connected: {name} {addr}")
            # Don't enable Save & Connect after connection - it's already connected
            self.scan_page.btn_save_connect.setEnabled(False)
            self.scan_page.btn_start_trial.setEnabled(False)  # Enabled after torque calibration
            try:
                self.scan_page.btn_calibrate_torque.setEnabled(self.rt_bridge.metadata_ready)
            except Exception as e:
                self.logger.error(f"Failed to enable calibrate torque button: {e}")
                self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to update UI on connection: {e}")
            self.logger.debug(traceback.format_exc())
        # Clear old plot data on reconnect
        try:
            self.trial_page.clear_plots()
        except Exception as e:
            self.logger.error(f"Failed to clear plots on connection: {e}")
            self.logger.debug(traceback.format_exc())
        # If the handshake already ran, push matrix/values into the settings page.
        try:
            if self._controller_matrix:
                self.settings_page.set_controller_matrix(self._controller_matrix)
                self.settings_page.set_controller_values(self._controller_values)
        except Exception as e:
            self.logger.error(f"Failed to sync settings page after connect: {e}")
            self.logger.debug(traceback.format_exc())

    def _show_disconnect_warning(self):
        """Show disconnect warning dialog (called after disconnect handling completes)."""
        try:
            QtWidgets.QMessageBox.warning(
                self, 
                "Device Disconnected", 
                "The device has been unexpectedly disconnected.\n\nMotor stop is unconfirmed. Use the hardware stop or cut motor power before handling the mechanism.\n\nThe trial CSV has been closed."
            )
        except Exception as e:
            self.logger.error(f"Failed to show disconnect warning: {e}")
            self.logger.debug(traceback.format_exc())

    @QtCore.Slot()
    def _on_dev_disconnected(self):
        self._pending_param_updates.clear()
        self._telemetry_link_connected = False
        self._ble_connected_at = None
        self._buck_pgood_state = None
        self._buck_pgood_received_at = None
        self._render_buck_power_status()
        self.trial_page.set_telemetry_status("Data: disconnected; motor stop unconfirmed", stale=True)
        """Handle unexpected disconnects (intentional disconnects don't trigger this)."""
        self.logger.warning("Device disconnected unexpectedly")
        try:
            self._destroy_controller_db()
            self.scan_page.status.setText("Disconnected unexpectedly")
            self.scan_page.btn_save_connect.setEnabled(True)
            self.scan_page.btn_start_trial.setEnabled(False)
            try:
                self.scan_page.btn_calibrate_torque.setEnabled(False)
            except Exception as e:
                self.logger.error(f"Failed to disable calibrate torque button: {e}")
                self.logger.debug(traceback.format_exc())
            
            # Device is already disconnected, no need to send commands
            # (motorOff/stopTrial would fail with "Not connected" errors)
            self.logger.info("Device already disconnected - skipping motor off/stop trial commands")
            # Show non-blocking notification of unexpected disconnect
            # Use QTimer to defer the dialog so disconnect handling completes first
            try:
                QtCore.QTimer.singleShot(100, lambda: self._show_disconnect_warning())
            except Exception as e:
                self.logger.error(f"Failed to schedule disconnect warning dialog: {e}")
                self.logger.debug(traceback.format_exc())
            # Navigate back to the Scan page on unexpected disconnect
            self.stack.setCurrentWidget(self.scan_page)
            
            # Ensure CSV is closed and announce saved path
            if self._csv_file is not None:
                try:
                    self._csv_file.flush(); self._csv_file.close()
                    self.logger.info(f"CSV closed after disconnect: {self._csv_path_last}")
                except Exception as e:
                    self.logger.error(f"Failed to close CSV after disconnect: {e}")
                    self.logger.debug(traceback.format_exc())
                self._csv_file = None
                self._csv_writer = None
                self._csv_header_written = False
                self._t0 = None
                self._mark_counter = 0  # Reset mark counter
                try:
                    if self._csv_path_last:
                        self.scan_page.status.setText(f"Unexpected disconnect. CSV saved: {self._csv_path_last}")
                except Exception as e:
                    self.logger.error(f"Failed to update status after disconnect: {e}")
                    self.logger.debug(traceback.format_exc())
                try:
                    self.trial_page.update_mark_count(0)
                except Exception as e:
                    self.logger.error(f"Failed to reset mark count after disconnect: {e}")
                    self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to handle device disconnect: {e}")
            self.logger.debug(traceback.format_exc())

    def _start_csv_auto(self):
        # Save within this repository's Python_GUI/Saved_Data.
        base_dir = os.path.dirname(__file__)
        save_dir = os.path.join(base_dir, "Saved_Data")
        try:
            os.makedirs(save_dir, exist_ok=True)
        except Exception as e:
            self.logger.error(f"Failed to create Saved_Data directory: {e}")
            self.logger.debug(traceback.format_exc())
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        # Add preamble if set
        if self._csv_preamble:
            fname = os.path.join(save_dir, f"{self._csv_preamble}_trial_{ts}.csv")
        else:
            fname = os.path.join(save_dir, f"trial_{ts}.csv")
        try:
            self._csv_file = open(fname, "w", newline="")
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_header_written = False
            self._t0 = None
            self._mark_counter = 0  # Reset mark counter for new trial
            self._csv_path_last = fname
            self.logger.info(f"Started CSV logging to: {fname}")
            try:
                self.scan_page.status.setText(f"Logging to {fname}")
            except Exception as e:
                self.logger.error(f"Failed to update status with CSV path: {e}")
                self.logger.debug(traceback.format_exc())
            try:
                self.trial_page.update_mark_count(0)
            except Exception as e:
                self.logger.error(f"Failed to reset mark count: {e}")
                self.logger.debug(traceback.format_exc())
        except Exception as e:
            self.logger.error(f"Failed to start CSV auto-logging: {e}")
            self.logger.debug(traceback.format_exc())
            self._csv_file = None
            self._csv_writer = None
