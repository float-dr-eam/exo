"""Offscreen regression checks for GUI metadata, grouped BLE writes, and axes.

Run with the GUI's Python and -B. Tests use this repository's Python_GUI by
default. Optional GUI_STAGE_ROOT explicitly selects an alternate source overlay.
"""
import asyncio
import csv
import importlib.util
import logging
import os
import pathlib
import struct
import sys
import threading
import unittest
import zlib
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = pathlib.Path(__file__).resolve().parents[2]
GUI = ROOT / 'Python_GUI'
STAGE = pathlib.Path(os.environ.get('GUI_STAGE_ROOT', GUI))
sys.path.insert(0, str(GUI))
from PySide6 import QtWidgets


def load(name, relative):
    spec = importlib.util.spec_from_file_location(name, STAGE / relative)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


handshake = load('utils.handshake_payload', 'utils/handshake_payload.py')
manager_module = load('fixed_manager', 'services/QtExoDeviceManager.py')
bridge_module = load('fixed_bridge', 'services/RtBridge.py')
page_module = load('fixed_page', 'pages/ActiveTrialPage.py')
Manager = manager_module.QtExoDeviceManager
app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def body_bytes():
    names = ','.join(f'channel{i}' for i in range(11))
    return (f'f,|t,{names}|Hip(L),65,step,7,amplitude,duration|'
            'v,65,7,1,2000|,??').encode('ascii')


def envelope(body=None):
    body = body or body_bytes()
    return f'HS2,{len(body)},{zlib.crc32(body) & 0xFFFFFFFF:08X}|'.encode() + body + b'\n'


class MetadataTests(unittest.TestCase):
    def bridge(self):
        b = bridge_module.RtBridge()
        self.addCleanup(lambda b=b: b._handshake_timer.stop())
        self.addCleanup(lambda b=b: b._data_rate_timer.stop())
        return b

    def test_crc_and_arbitrary_chunk_boundaries(self):
        expected = envelope()
        for chunk_size in (1, 7, 19, 64, len(expected)):
            b = self.bridge()
            names, matrices, acknowledgements = [], [], []
            b.parameterNamesReceived.connect(names.append)
            b.controllerMatrixReceived.connect(matrices.append)
            b.handshakeControlRequested.connect(acknowledgements.append)
            b.feed_bytes(b'READY')
            for pos in range(0, len(expected), chunk_size):
                b.feed_bytes(expected[pos:pos + chunk_size])
            self.assertEqual(len(names), 1)
            self.assertEqual(len(names[0]), 11)
            self.assertEqual(matrices[0][0][1:4], ['65', 'step', '7'])
            self.assertEqual(acknowledgements, [f'@{zlib.crc32(body_bytes()) & 0xFFFFFFFF:08X}'.encode()])
            self.assertTrue(b.metadata_ready)

    def test_missing_chunk_rejected_before_metadata_and_retry_recovers(self):
        b = self.bridge()
        names, acknowledgements = [], []
        b.parameterNamesReceived.connect(names.append)
        b.handshakeControlRequested.connect(acknowledgements.append)
        original = envelope()
        damaged = original[:38] + original[57:]
        b.feed_bytes(b'READY')
        b.feed_bytes(damaged)
        self.assertEqual(names, [])
        self.assertEqual(acknowledgements, [b'!'])
        self.assertFalse(b.metadata_ready)
        b.feed_bytes(b'READY')
        b.feed_bytes(original)
        self.assertEqual(len(names), 1)
        self.assertTrue(acknowledgements[-1].startswith(b'@'))

    def test_crc_change_and_timeout_retry_limit(self):
        b = self.bridge()
        acknowledgements, errors, names = [], [], []
        b.handshakeControlRequested.connect(acknowledgements.append)
        b.handshakeFailed.connect(errors.append)
        b.parameterNamesReceived.connect(names.append)
        bad = envelope().replace(b'channel0', b'CHANNEL0')
        b.feed_bytes(b'READY')
        b.feed_bytes(bad)
        for _ in range(2):
            b._on_handshake_timeout()
        self.assertEqual(acknowledgements, [b'!'] * 2)
        self.assertEqual(len(errors), 1)
        self.assertEqual(names, [])
        self.assertFalse(b._handshake_timer.isActive())
        b.reset_for_new_ble_session()
        self.assertEqual(b._handshake_retries, 0)
        self.assertEqual(b._handshake_timer.interval(), 40000)

    def test_legacy_and_inline_fetch_prefix(self):
        body = body_bytes().replace(b'f,|t,', b'f,t,')
        decoded, ack, legacy = handshake.decode_handshake_payload(body.decode())
        self.assertTrue(legacy)
        self.assertEqual(ack, b'$')
        b = self.bridge()
        names = []
        b.parameterNamesReceived.connect(names.append)
        b.feed_bytes(b'READY')
        b.feed_bytes(body + b'\n')
        self.assertEqual(len(names[0]), 11)


class AxisTests(unittest.TestCase):
    def test_source_changes_do_not_multiply_ticks_by_1000(self):
        p = page_module.ActiveTrialPage()
        p.set_channel_labels(['R feedback', 'R desired', 'L feedback', 'L desired'])
        for source in ((3, 2), (3, 3), (3, 2)):
            for plot in (p.plot_top, p.plot_bottom):
                plot.getAxis('left').setRange(-0.25, 0.25)
            p.set_torque_sources(source)
            for plot in (p.plot_top, p.plot_bottom):
                axis = plot.getAxis('left')
                self.assertEqual(axis.autoSIPrefixScale, 1)
                self.assertEqual(axis.labelUnitPrefix, '')
                self.assertEqual(axis.tickStrings([-0.05], axis.autoSIPrefixScale * axis.scale, 0.01), ['-0.05'])
        p.close()


class MainWindowTests(unittest.TestCase):
    def test_handshake_waits_for_crc_and_connected_does_not_reset_it(self):
        import pages
        import services
        from utils import SettingsManager
        with patch.object(pages, 'ActiveTrialPage', page_module.ActiveTrialPage), \
             patch.object(services, 'QtExoDeviceManager', Manager), \
             patch.object(services, 'RtBridge', bridge_module.RtBridge):
            window_module = load('fixed_window', 'MainWindow.py')
        with patch.object(Manager, '_setup_logging', lambda this: setattr(this, 'logger', logging.getLogger('test.window'))), \
             patch.object(SettingsManager, 'save_settings', lambda *args, **kwargs: None), \
             patch.object(SettingsManager, 'purge_ble_device_controller_prefs', lambda *args, **kwargs: None):
            w = window_module.MainWindow()
            w._clear_ble_prefs_on_new_connection = lambda: None
            sent = []
            w.qt_dev._queue_command = lambda label, packets, **kwargs: sent.extend(payload for payload, _ in packets)
            w.qt_dev.sessionStarting.emit()
            w.qt_dev.connected.emit('Test', '00:00')
            self.assertFalse(w.scan_page.btn_start_trial.isEnabled())
            self.assertFalse(w.scan_page.btn_calibrate_torque.isEnabled())
            w.qt_dev.dataReceived.emit(b'READY')
            expected = envelope()
            w.qt_dev.dataReceived.emit(expected[:-1])
            self.assertEqual(w._param_names, [])
            self.assertEqual(sent, [])
            w.qt_dev.dataReceived.emit(expected[-1:])
            self.assertTrue(w.rt_bridge.metadata_ready)
            self.assertEqual(len(w._param_names), 11)
            self.assertEqual(len(sent), 1)
            self.assertTrue(sent[0].startswith(b'@'))
            self.assertTrue(w.scan_page.btn_calibrate_torque.isEnabled())
            # A delayed connected slot must not erase already verified metadata.
            w.qt_dev.connected.emit('Test', '00:00')
            self.assertTrue(w.rt_bridge.metadata_ready)
            self.assertEqual(len(w._controller_matrix), 1)
            self.assertTrue(w.scan_page.btn_calibrate_torque.isEnabled())
            self.assertFalse(w.scan_page.btn_start_trial.isEnabled())
            sent.clear()
            request = [True, 65, 7, 0, 1]
            w._on_apply_settings(request)
            self.assertEqual(len(sent), 2)
            ack = dict(joint_id=65, controller_id=7, param_index=0, accepted=True)
            w._on_param_update_ack(ack)
            self.assertEqual(len(w._pending_param_updates), 1)
            w._on_apply_settings(request)
            self.assertEqual(len(sent), 2)
            key = ('33', '7', 0)
            w._on_param_update_timeout(key, w._pending_param_updates[key][0]['token'])
            w._on_param_update_ack(dict(ack, joint_id=33))
            self.assertTrue(w._param_uncertain)
            w._on_device_start()
            w._on_apply_settings(request)
            self.assertEqual(len(sent), 2)
            w._on_device_stop_motors()
            self.assertEqual(sent[-1], b'w')
            w._reset_param_session()
            w._csv_writer, w._last_rt_received = object(), -5
            w._on_apply_settings(request)
            w._csv_writer = None
            self.assertEqual(len(sent), 3)
            w._on_apply_settings(request)
            w._on_param_update_ack(dict(ack, joint_id=33))
            w._on_param_update_ack(ack)
            self.assertFalse(w._pending_param_updates)
            self.assertFalse(w._control_request_blocker())
            # 复现 16:18:26。写入一次后丢回执，分片读回当前值，旧序号和近似值都不能放行。
            sent.clear()
            key = ('65', '11', 2)
            def reply(tag, value):
                payload = struct.pack('<BBBHf', 65, 11, 2, tag, value)
                frame = b'Sv9c' + b''.join(f'{b*100}n'.encode() for b in payload)
                for i in range(0, len(frame), 19):
                    w.qt_dev.dataReceived.emit(frame[i:i+19])
            w._on_apply_settings([False, 65, 11, 2, 5.0])
            token = w._pending_param_updates[key][0]['token']
            reply(token, 5.0)
            self.assertIn(key, w._pending_param_updates)
            w._query_pending_parameter(key, token)
            body = struct.pack('<cBBBH', b'v', 65, 11, 2, token)
            self.assertEqual(sent[1], body + struct.pack('<I', zlib.crc32(body)))
            reply(token-1, 5.0)
            reply(token, 5.001)
            self.assertIn(key, w._pending_param_updates)
            reply(token, 5.0)
            self.assertFalse(w._control_request_blocker())
            w._query_pending_parameter(key, token)
            w._on_param_update_timeout(key, token)
            self.assertEqual([b[:1] for b in sent], [b'f', b'v'])
            w._on_apply_settings([False, 65, 11, 2, 7.0])
            w.qt_dev.dataReceived.emit(b'Sa5c6500n1100n200n100n0n')
            self.assertIn(key, w._pending_param_updates)
            w._query_pending_parameter(key, token+1)
            reply(token, 5.0)
            self.assertIn(key, w._pending_param_updates)
            reply(token+1, 7.0)
            self.assertFalse(w._control_request_blocker())
            w._reset_param_session()
            self.assertFalse(w._readback_required)
            w.rt_bridge._handshake_timer.stop()
            w.rt_bridge._data_rate_timer.stop()
            w._telemetry_timer.stop()
            w.close()


class FakeClient:
    is_connected = True

    def __init__(self, *, hang=False):
        self.calls = []
        self.active = self.max_active = 0
        self.hang = hang
        self.entered = asyncio.Event()

    async def write_gatt_char(self, uuid, payload, response):
        self.active += 1
        self.max_active = max(self.max_active, self.active)
        try:
            self.calls.append((bytes(payload), response))
            self.entered.set()
            if self.hang:
                await asyncio.sleep(60)
            else:
                await asyncio.sleep(0.002)
        finally:
            self.active -= 1

    async def disconnect(self):
        self.is_connected = False


class WriteTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        with patch.object(Manager, '_setup_logging', lambda this: setattr(this, 'logger', logging.getLogger('test.ble'))):
            self.manager = Manager()
        self.manager._loop = asyncio.get_running_loop()
        self.manager._loop_thread = threading.current_thread()
        self.manager._is_connected = True
        self.manager._session_generation = 1
        self.client = self.manager._client = FakeClient()
        self.errors = []
        self.manager.error.connect(self.errors.append)

    async def test_parameter_fsr_and_pause_commands_never_interleave(self):
        m = self.manager
        futures = [m.updateTorqueValues([True, 65, 7, 0, 1]), m.sendFsrValues(0.25, 0.35), m.motorOff()]
        results = await asyncio.gather(*(asyncio.wrap_future(f) for f in futures))
        self.assertEqual(results, [True] * 3)
        payloads = [call[0] for call in self.client.calls]
        expected = [bytes.fromhex('66410700000000000000f03f511e7aeb'),
                    bytes.fromhex('66210700000000000000f03f6988aebb')]
        expected += [b'R', struct.pack('<d', 0.25), struct.pack('<d', 0.35), b'w']
        self.assertEqual(payloads, expected)
        self.assertEqual(self.client.max_active, 1)
        self.assertEqual(self.errors, [])

    async def test_queued_old_session_command_never_targets_new_client(self):
        m = self.manager
        m._write_lock = asyncio.Lock()
        await m._write_lock.acquire()
        old = m.motorOff()
        await asyncio.sleep(0)
        old_client = self.client
        new_client = FakeClient()
        m._client = new_client
        m._session_generation += 1
        m._write_lock.release()
        self.assertFalse(await asyncio.wrap_future(old))
        self.assertEqual(old_client.calls, [])
        self.assertEqual(new_client.calls, [])
        m._mark_disconnected('old callback', client=old_client)
        self.assertIs(m._client, new_client)
        self.assertTrue(m._is_connected)

    async def test_disconnect_mid_group_stops_remaining_arguments(self):
        m = self.manager
        future = m.sendFsrValues(0.25, 0.35)
        await self.client.entered.wait()
        m._mark_disconnected('test link loss', client=self.client)
        self.assertFalse(await asyncio.wrap_future(future))
        self.assertEqual([p for p, _ in self.client.calls], [b'R'])

    async def test_timeout_is_reported_and_session_is_closed(self):
        m = self.manager
        self.client.hang = True
        m._write_timeout_s = 0.01
        with self.assertRaises(asyncio.TimeoutError):
            await asyncio.wrap_future(m.motorOff())
        await asyncio.sleep(0)
        self.assertFalse(m._is_connected)
        self.assertFalse(self.client.is_connected)
        self.assertTrue(self.errors)

    async def test_pause_play_avoids_att_response_wait_and_keeps_session(self):
        # Model the observed ATT-response stall, not radio/hardware behavior.
        client = self.client
        original = client.write_gatt_char

        async def response_stalls(uuid, payload, response):
            if response:
                await asyncio.sleep(60)
            await original(uuid, payload, response)

        client.write_gatt_char = response_stalls
        self.manager._write_timeout_s = 0.2
        for _ in range(12):
            self.assertTrue(await asyncio.wrap_future(self.manager.motorOff()))
            self.assertTrue(await asyncio.wrap_future(self.manager.motorOn()))
        self.assertEqual(client.calls, [(p, False) for _ in range(12) for p in (b'w', b'x')])
        self.assertTrue(self.manager._is_connected)
        self.assertEqual(self.errors, [])

    async def test_cancellation_resistant_backend_does_not_extend_timeout(self):
        m = self.manager
        release = asyncio.Event()

        async def uncooperative_write(uuid, payload, response):
            try:
                await asyncio.sleep(60)
            except asyncio.CancelledError:
                await release.wait()  # Windows operation takes time to cancel.

        self.client.write_gatt_char = uncooperative_write
        m._write_timeout_s = 0.01
        start = asyncio.get_running_loop().time()
        try:
            with self.assertRaises(asyncio.TimeoutError):
                await asyncio.wait_for(asyncio.wrap_future(m.motorOn()), timeout=0.3)
            self.assertLess(asyncio.get_running_loop().time() - start, 0.25)
            self.assertFalse(m._is_connected)
            self.assertTrue(m._retired_ble_tasks)
            self.assertIsNone(m.motorOn())  # No automatic late resume/retry.
        finally:
            release.set()
            await asyncio.sleep(0.01)
        self.assertFalse(m._retired_ble_tasks)

    async def test_rapid_pause_play_writes_remain_serialized(self):
        futures = [f() for _ in range(6) for f in (self.manager.motorOff, self.manager.motorOn)]
        self.assertTrue(all(await asyncio.gather(*(asyncio.wrap_future(f) for f in futures))))
        self.assertEqual(self.client.max_active, 1)
        self.assertEqual(self.client.calls, [(p, False) for _ in range(6) for p in (b'w', b'x')])

    async def test_disconnect_cleanup_also_has_a_hard_caller_bound(self):
        m = self.manager
        release = asyncio.Event()

        async def uncooperative_disconnect():
            try:
                await asyncio.sleep(60)
            except asyncio.CancelledError:
                await release.wait()

        self.client.hang = True
        self.client.disconnect = uncooperative_disconnect
        m._write_timeout_s = 0.01
        try:
            with self.assertRaises(asyncio.TimeoutError):
                await asyncio.wait_for(asyncio.wrap_future(m.motorOff()), 0.3)
            self.assertFalse(m._is_connected)
        finally:
            release.set()
            await asyncio.sleep(0.01)
        self.assertFalse(m._retired_ble_tasks)

    async def test_python310_timeout_fallback_path(self):
        # Exercise the same fallback selected on the user's Python 3.10, using
        # the installed interpreter; this is not a full Python 3.10 OS test.
        saved = asyncio.timeout
        del asyncio.timeout
        try:
            legacy = load('python310_manager', 'services/QtExoDeviceManager.py')
        finally:
            asyncio.timeout = saved
        with self.assertRaises(asyncio.TimeoutError):
            async with legacy.async_timeout(0.01):
                await asyncio.sleep(60)


if __name__ == '__main__':
    unittest.main(verbosity=2)
