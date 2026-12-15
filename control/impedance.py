"""Bounded joint spring/damper overlay for the existing 10 mm, 10 degree hold."""
import argparse
import json
import math
from pathlib import Path
import signal
import struct
import time

from gripper_width import DEFAULT_URDF, Kinematics
from hold_snapshot import DEFAULT_PORT, HlsBus, snapshot
from hls_bus import BusError

IDS = (1, 2, 3, 4)
PERIOD = .04
MAX_DT = .09
CAP = 4
ROOT = Path(__file__).resolve().parent


def fixture():
    model = Kinematics(DEFAULT_URDF, ROOT / 'calibration.json')
    pose = model.parallel(10, tilt=10)
    goals = {s['id']: s['encoder_ticks'] for s in pose['servos']}
    if not pose['hardware_targets_ready'] or goals != {1:1872, 2:2338, 3:2338, 4:1872}:
        raise ValueError('姿态参考已变，需重新验证外环')
    for s in pose['servos']:
        span = s['travel_ticks']
        if not span['min']+20 <= goals[s['id']] <= span['max']-20:
            raise ValueError('试验姿态行程余量不足')
    return goals


class Spring:
    def __init__(self, goals):
        self.goals = goals.copy()
        self.previous = None
        self.velocity = dict.fromkeys(IDS, 0.)
        self.command = goals.copy()

    def step(self, positions, dt):
        if not .015 <= dt <= MAX_DT:
            raise BusError('反馈周期异常')
        out = {}
        for i in IDS:
            q = positions[i]
            error = self.goals[i] - q
            if abs(error) > 18:
                raise BusError(f'ID {i} 偏移过大')
            delta = q - self.previous[i] if self.previous else 0
            if abs(delta) > 10:
                raise BusError(f'ID {i} 位置突变')
            v = self.velocity[i] + dt/(.10 + dt)*(delta/dt - self.velocity[i])
            self.velocity[i] = v
            # Dead zone on spring only. Velocity opposes measured movement.
            spring = math.copysign(max(0, abs(error)-2), error)
            bias = round(.30*spring - .008*v)
            desired = self.goals[i] + max(-CAP, min(CAP, bias))
            old = self.command[i]
            out[i] = max(old-1, min(old+1, desired))
        self.previous = positions.copy()
        self.command = out
        return out


def send(bus, targets):
    bus.sync(42, {i:struct.pack('<H', targets[i]) for i in IDS})


def feedback(bus, expected):
    positions = {}
    for i in IDS:
        data = bus.read(i, 40, 26)
        target = int.from_bytes(data[2:4], 'little')
        if (data[0] != 1 or data[25] or target != expected[i] or
                not 68 <= data[22] <= 80 or data[23] >= 50):
            raise BusError(f'ID {i} 使能、目标或诊断状态异常')
        positions[i] = int.from_bytes(data[16:18], 'little')
    return positions


def run(bus, seconds, active):
    goals = fixture()
    initial = snapshot(bus)
    for i, s in initial.items():
        if (s['raw'][:10] != '032e000a1f' or s['mode'] != 4 or s['moving'] or
                s['target'] != goals[i] or abs(s['position']-goals[i]) > 4 or
                (s['reg44'], s['speed'], s['torque']) != (0, 1000, 1000)):
            raise BusError(f'ID {i} 不在已验证的网页参数与试验姿态')
    loop = Spring(goals)
    expected = goals.copy()
    rows = []
    start = time.monotonic()
    last = None
    wrote = False
    try:
        while time.monotonic()-start < seconds:
            begin = time.monotonic()
            q = feedback(bus, expected)
            now = time.monotonic()
            if now-begin > PERIOD:
                raise BusError('四轴采样超时')
            command = loop.step(q, PERIOD if last is None else now-last)
            last = now
            if active and command != expected:
                wrote = True
                send(bus, command)
                expected = command
            rows.append([now-start, q, command])
            time.sleep(max(0, PERIOD-(time.monotonic()-begin)))
        if active and wrote and expected != goals:
            send(bus, goals)
        time.sleep(.02)
        feedback(bus, goals)
    except BaseException:
        # Never re-enable an axis after a fault or a user stop.
        if active and wrote:
            bus.sync(40, dict.fromkeys(IDS, b'\0'))
        raise
    return dict(active=active, wrote=wrote, goals=goals, samples=rows)


def stop(*_):
    raise KeyboardInterrupt


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='允许临时同步写入目标位置')
    parser.add_argument('--seconds', type=float, default=5.)
    parser.add_argument('--log', type=Path)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 15:
        parser.error('时长范围 1–15 秒')
    signal.signal(signal.SIGTERM, stop)
    with HlsBus(DEFAULT_PORT, 1000000) as bus:
        bus.timeout = .035
        result = run(bus, args.seconds, args.execute)
    if args.log:
        args.log.write_text(json.dumps(result))
    rows = result['samples']
    print('frames', len(rows), 'wrote', result['wrote'], 'max_bias_ticks',
          max(abs(u[i]-result['goals'][i]) for _,q,u in rows for i in IDS),
          'last_positions', rows[-1][1])
