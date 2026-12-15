"""Read-only: summarize encoder-derived tip motion, never infer force from raw registers."""
import argparse
import json
from pathlib import Path
from statistics import median
import time

from gripper_width import Kinematics, DEFAULT_URDF, DEG
from hold_snapshot import HlsBus, DEFAULT_PORT, snapshot

ROOT = Path(__file__).resolve().parent
MODEL = Kinematics(DEFAULT_URDF, ROOT / 'calibration.json')
REF = json.loads(MODEL.reference.read_text())['servos']


def tips(row):
    # Use the same material point on each pad even if the contact point slides.
    result = {}
    for side, a, b in [('left', '2', '1'), ('right', '3', '4')]:
        q, e = [(row[i]['position'] - REF[i]['urdf_zero_ticks']) * DEG for i in (a, b)]
        faces = MODEL.parallel_faces(MODEL.forward(q, e), q + e)
        if 'pad_edges_xz_mm' not in faces:
            raise ValueError('姿态超出指面模型范围')
        result[side] = faces['pad_edges_xz_mm'][side][-1][0]
    return result


def summary(rows):
    if not rows:
        raise ValueError('缺少样本')
    axes = {}
    for i in REF:
        values = [row[i] for row in rows]
        span = REF[i]['travel_ticks']
        axes[i] = {
            'position': median(s['position'] for s in values),
            'outside': any(not span['min'] <= s['position'] <= span['max'] for s in values),
            'error_deg': round(median(s['position']-s['target'] for s in values)*DEG, 4),
            'load_raw': sorted({s['load_raw'] for s in values}),
            'current_raw': sorted({s['current_raw'] for s in values}),
        }
    distances = []
    for row in rows:
        p = tips(row)
        distances.append(p['right']-p['left'])
    return dict(samples=len(rows), axes=axes, tip_x_span_mm=round(median(distances), 4),
                holding=all(s['enabled']==1 and not s['fault'] for r in rows for s in r.values()))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('file', type=Path, help='新建采样文件或已有记录')
    ap.add_argument('--capture', action='store_true', help='只读采集约两秒')
    args = ap.parse_args()
    if args.capture:
        with args.file.open('x') as out, HlsBus(DEFAULT_PORT, 1000000) as bus:
            rows = []
            start = time.monotonic()
            while time.monotonic()-start < 2:
                rows.append(snapshot(bus))
                time.sleep(.04)
            json.dump({'capture': rows}, out)
    data = json.loads(args.file.read_text())
    print(json.dumps({k: summary(v) for k,v in data.items() if isinstance(v,list)}, indent=2))
