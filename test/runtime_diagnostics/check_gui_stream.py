"""Replay BLE boundaries and real CSV through the Qt parser, without hardware."""
import csv
import importlib.util
import math
import os
from pathlib import Path
import runpy
import sys

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
root = Path(__file__).resolve().parents[2]
gui = Path(sys.argv[1]) if len(sys.argv) > 1 else root / 'Python_GUI'
sys.path.insert(0, str(gui))
# An explicitly supplied overlay permits comparing an alternate GUI revision.
if len(sys.argv) > 2:
    overlay = Path(sys.argv[2])
    for package in ('utils', 'services', 'pages'):
        __import__(package)
    for name in ('utils.rt_frame_parser', 'services.RtBridge', 'pages.ActiveTrialPage'):
        spec = importlib.util.spec_from_file_location(name, overlay.joinpath(*name.split('.')).with_suffix('.py'))
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        parent, symbol = name.rsplit('.', 1)
        setattr(sys.modules[parent], symbol, getattr(module, symbol, module))

from utils.rt_frame_parser import RtFrameParser

def frame(values, command='?'):
    return f'S{command}{len(values)}c' + ''.join(f'{round(v*100)}n' for v in values)

values = [.01, 1, -.02, 1, 0, 0, 0, 0, 0, 0, 0, 2, 2]
wire = frame(values)
for split in range(len(wire) + 1):
    parser = RtFrameParser()
    assert parser.feed(wire[:split]) + parser.feed(wire[split:]) == [('?', values)]
parser = RtFrameParser()
assert parser.feed(wire + frame(values[:11])) == [('?', values), ('?', values[:11])]
for corrupt in ('S?13c12n4', 'S?99c0n', 'S?13cnope' + 'n0'*12 + 'n', 'S?13c' + '9'*300):
    parser = RtFrameParser()
    assert parser.feed(corrupt + wire) == [('?', values)]
    assert parser.rejected > 0
parser = RtFrameParser()
assert parser.feed('S?13c100n') == []
parser.reset()
assert parser.feed(wire) == [('?', values)]
for state in (0, 1, 2):
    pgood_frame = frame([state], '~')
    for split in range(len(pgood_frame) + 1):
        parser = RtFrameParser()
        assert parser.feed(pgood_frame[:split]) + parser.feed(pgood_frame[split:]) == [('~', [float(state)])]
parser = RtFrameParser()
assert parser.feed('S~2c100n200n' + frame(values)) == [('?', values)]
assert parser.rejected > 0

csv_path = Path(os.environ.get('OPENEXO_GUI_REPLAY_CSV',
    str(root / 'doc/achieve/evidence/2026-10-22/trial_20261022_221751.csv')))
rows = list(csv.DictReader(csv_path.open(encoding='utf-8-sig')))
samples = []
for row in rows:
    sample = []
    for key in list(row)[2:12]:
        value = float(row[key])
        sample.append(value if math.isfinite(value) else 0.0)
    sample += [0, 2 if row['Torque Source (R)']=='current_estimate' else 3,
               2 if row['Torque Source (L)']=='current_estimate' else 3]
    samples.append(sample)
stream = ''.join(frame(sample) for sample in samples)
for chunk_size in (1, 19, 20, 64, 244, len(stream)):
    parser = RtFrameParser()
    actual = []
    for start in range(0, len(stream), chunk_size):
        actual.extend(sample for _, sample in parser.feed(stream[start:start+chunk_size]))
    assert actual == samples and not parser.buffer

# Existing source-label, CSV, stale/recovery, disconnect and GUI rendering checks.
sys.argv = [str(root / 'test/motor_feedback/check_gui.py'), str(gui)]
state = runpy.run_path(sys.argv[0])
app, window = state['app'], state['window']
window._csv_writer = None
bridge = window.rt_bridge
got, acks = [], []
power_states = []
bridge.rtDataUpdated.connect(got.append)
bridge.paramUpdateAckReceived.connect(acks.append)
bridge.buckPowerGoodUpdated.connect(power_states.append)
bridge.reset_for_new_ble_session()
ack = frame([65, 7, 8, 1, 0], 'a')
for char in wire + ack + frame([0], '~') + frame([1], '~') + frame([2], '~') + wire:
    bridge.feed_bytes(char.encode())
assert len(got) == 2 and acks[-1]['joint_id'] == 65 and acks[-1]['accepted']
assert power_states == [0, 1, 2]
assert 'initializing' in window.lbl_buck_power_status.text()
window._telemetry_link_connected = True
window._on_buck_power_good_update(1)
assert 'power-good reported' in window.lbl_buck_power_status.text()
window._on_buck_power_good_update(0)
assert 'PGOOD LOW' in window.lbl_buck_power_status.text()
window._render_buck_power_status(stale=True)
assert 'stale' in window.lbl_buck_power_status.text()
window._telemetry_link_connected = False
window._render_buck_power_status()
assert 'BLE disconnected' in window.lbl_buck_power_status.text()
page = window.trial_page
page._block_index = 0
page._update_labels()
assert page.plot_top.getAxis('left').labelUnits == 'N·m'
assert not page.plot_top.getAxis('left').autoSIPrefix
assert page.plot_top.getViewBox().state['limits']['yRange'][0] == .5
page.clear_plots()
page.apply_values([-.01, 0, -.02, 0])
page._real_data_t0 -= 1
page.apply_values([0, 0, 0, 0])
assert len(page.t_vals) == 3 and math.isnan(page.top_cmd_vals[-2])
assert page.curve_top_cmd.opts['connect'] == 'finite'
print(f'PASS: all BLE split points, coalesced/corrupt frames, session reset, fragmented ACK and {len(samples)} CSV rows at six chunk sizes; units/scale/gap checks')
