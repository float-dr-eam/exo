"""Extract a small, attributed walking example; original MAT stays in .pio/.

Usage: python doc/assets/extract_gait_reference.py .pio/gait_reference/p1_5StridesData.mat
Requires scipy only for extraction. The retained CSV is enough for later plotting.
"""
from pathlib import Path
import hashlib
import json
import sys
import numpy as np
from scipy.io import loadmat

source = Path(sys.argv[1])
assert hashlib.md5(source.read_bytes()).hexdigest() == '470283993cd5de385665e1de9428912a'
out = Path(__file__).resolve().parent
d = loadmat(source, simplify_cells=True)['data'][19]  # participant 1, trial 20
b, k, m = d['Link_Model_Based'], d['Kinetic_Kinematic'], d['TargetData']
n = len(b['l_hip_angle'])
t = np.arange(n) / 120.0
fields = {'time_s': t}
for side in ['l', 'r']:
    for variable, unit in [('angle', 'deg'), ('vel', 'deg_s'), ('moment', 'nm_kg')]:
        fields[f'{side}_hip_{variable}_{unit}'] = b[f'{side}_hip_{variable}'][:, 0]
for side in ['l', 'r']:
    for joint, key in [('hip', f'{side}ThProxEndPos'), ('knee', f'{side}ThDistEndPos'),
                       ('ankle', 'lSkDistEndPos' if side == 'l' else 'rShDistEndPos')]:
        for dim, label in enumerate('xyz'):
            fields[f'{side}_{joint}_{label}_m'] = k[key][:, dim]
    for name, marker in [('toe', '5TH'), ('heel', 'CAL'), ('shoulder', 'AC'),
                         ('elbow', 'EP'), ('wrist', 'WR')]:
        for dim, label in enumerate('xyz'):
            fields[f'{side}_{name}_{label}_m'] = m[f'{side.upper()}{marker}_pos_proc'][:, dim]

hs, toe = {}, {}
for side, plate in [('l', 1), ('r', 2)]:
    force = d['Force'][f'force{plate}'][:, 2]
    contact = (force > 40).astype(int)
    hs[side] = (np.flatnonzero(np.diff(contact) == 1) + 1) / 1200.0
    toe[side] = (np.flatnonzero(np.diff(contact) == -1) + 1) / 1200.0
    fields[f'{side}_fz_n'] = np.interp(t, np.arange(len(force))/1200.0, force)
start, end = hs['l'][2:4]
toe_time = toe['l'][(toe['l'] > start) & (toe['l'] < end)][0]
np.savetxt(out/'gait_reference_p1_trial20.csv', np.column_stack(list(fields.values())),
           delimiter=',', header=','.join(fields), comments='', fmt='%.8f')
meta = {
    'authors': 'Tim J. van der Zee, Emily M. Mundinger, Arthur D. Kuo',
    'paper': 'https://doi.org/10.1038/s41597-022-01817-1',
    'dataset': 'https://doi.org/10.6084/m9.figshare.16530939.v4',
    'source_file': source.name, 'download': 'https://ndownloader.figshare.com/files/35133781',
    'source_md5': '470283993cd5de385665e1de9428912a',
    'license': 'CC BY 4.0', 'license_url': 'https://creativecommons.org/licenses/by/4.0/',
    'participant': 1, 'trial': 20, 'speed_m_s': 1.25,
    'conditions': 'Treadmill walking, preferred step length/frequency; no exoskeleton assistance.',
    'selection': 'Third to fourth left GRF upward crossing of 40 N in the five-stride clip.',
    'stride_start_s': float(start), 'stride_end_s': float(end), 'left_toeoff_s': float(toe_time),
    'mocap_hz': 120, 'force_hz': 1200,
    'time_note': 'Relative clip time reconstructed from sample rates. MAT Time fields remain full-trial length; not used.',
    'signs': 'Native sagittal x component: hip flexion angle and flexion internal moment positive. No sign inversion.',
    'angle_zero': 'Source static reference standing posture; hip angle is thigh relative to pelvis, not global thigh inclination.',
    'moments': 'Source inverse-dynamics net joint moments, normalized by body mass; not individual muscle torque or EMG.',
    'pose_note': 'Measured joint centers and markers, sagittal projection (-lab Y, lab Z). Body outlines/head are illustration.',
    'changes': 'Selected subject/trial/columns; rebuilt relative time; derived contact events; no stride averaging or bilateral time shifting.',
    'source_documentation': 'https://github.com/timvanderzee/human-walking-biomechanics',
}
(out/'gait_reference_p1_trial20.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
print(json.dumps({'samples': n, 'stride_s': end-start, 'toeoff_percent': 100*(toe_time-start)/(end-start)}))
