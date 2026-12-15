"""Short, supported sponge trials. Load feedback is an uncalibrated proxy."""
import argparse
import json
import math
from pathlib import Path
import signal
import struct
import time
from statistics import median

from gripper_width import Kinematics, DEFAULT_URDF
from hold_snapshot import snapshot, HlsBus, DEFAULT_PORT
from hls_bus import BusError
from impedance import IDS, send

ROOT = Path(__file__).resolve().parent
PERIOD = .05
CAP = 200


def plan(width, tilt):
    if not 8 <= width <= 26 or tilt not in (0, 5, 10, 15):
        raise ValueError('海绵厚度 8–26 mm，单侧内倾 0、5、10 或 15°')
    model = Kinematics(DEFAULT_URDF, ROOT/'calibration.json')
    # Reserve 4 mm for insertion. Never close below the tested 10 mm gap.
    floor = max(10., width-5)
    count = math.ceil((width+4-floor)*8)
    path = []
    for n in range(count+1):
        gap = width+4-(width+4-floor)*n/count
        pose = model.parallel(gap, tilt=tilt)
        target = {}
        for s in pose['servos']:
            p, span = s['encoder_ticks'], s['travel_ticks']
            if not span or not span['min']+3 <= p <= span['max']-3:
                raise ValueError(f"{gap:.2f} mm 时 ID {s['id']} 行程余量不足，已拒绝")
            target[s['id']] = p
        if path and max(abs(target[i]-path[-1][i]) for i in IDS)>2:
            raise ValueError('路径不连续')
        path.append(target)
    return path


def validate(s, target=None, previous=None, cap=CAP):
    for i in IDS:
        a = s[i]
        if (a['fault'] or a['mode']!=4 or a['raw'][:10]!='032e000a1f' or
                not 6.8<=a['voltage']<=8.0 or a['temperature']>=50 or
                (a['current_raw'] & 32767)>125 or (a['load_raw'] & 1023)>200):
            raise BusError(f'ID {i} 型号或诊断值越界')
        if previous and abs(a['position']-previous[i]['position'])>10:
            raise BusError(f'ID {i} 位置突变')
        if target is None:
            if a['enabled'] or a['moving'] or (a['reg44'],a['speed'])!=(500,0):
                raise BusError(f'ID {i} 需要静止、卸力及原始速度和 44 号参数')
        elif (a['enabled']!=1 or a['target']!=target[i] or a['torque']!=cap or
              abs(a['position']-target[i])>18):
            raise BusError(f'ID {i} 指令回读或位置偏差异常')


class Grip:
    def __init__(self, path, strength, compression_mm=1.5):
        if not 0 <= compression_mm <= 2:
            raise ValueError('附加闭合行程范围 0–2 mm')
        self.stroke_steps = math.floor(8*compression_mm)
        if not 0<=strength<=1:
            raise ValueError('strength 范围 0–1')
        self.path = path
        self.goal = round(65+60*strength)
        self.index = 0
        self.history = []
        self.contact = None
        self.loss = 0
        self.one_side = 0
        self.frames = 0
        self.confirm = 0

    def step(self, state):
        self.frames += 1
        # Require bilateral shoulder resistance and inward tracking error.
        self.history.append([(state[i]['load_raw'] & 1023,
                              state[i]['target']-state[i]['position']) for i in (2,3)])
        self.history = self.history[-3:]
        if len(self.history)<3:
            return 'settling'
        load, error = [[median(row[j][k] for row in self.history) for j in range(2)]
                       for k in (0,1)]
        pressed = [l>=45 and e>=4 for l,e in zip(load,error)]
        if self.contact is None:
            # Accept a near-threshold pair only after sustained bilateral
            # resistance at a frozen command. Neither side may be unloaded.
            balanced = (min(load)>=40 and sum(load)>=90 and
                        max(load)-min(load)<=12 and min(error)>=4)
            self.confirm = self.confirm+1 if balanced else 0
            if all(pressed) or self.confirm>=3:
                self.contact = self.index
                return 'contact'
            if any(pressed):
                self.one_side += 1
                if self.one_side>=6:
                    raise BusError('单侧受阻')
                return 'checking'
            self.one_side = 0
            if self.index == len(self.path)-1:
                return 'no_contact'
            self.index += 1
            return 'approach'

        if min(load)<25 or min(error)<1:
            self.loss += 1
            if self.loss>=3:
                raise BusError('接触丢失，停止追夹')
            return 'checking'
        self.loss = 0
        # Nominal path resolution is at most 0.125 mm per step.
        if self.frames%3 == 0:
            if max(load)>self.goal+10 and self.index>0:
                self.index -= 1
                return 'relax'
            if max(load)<self.goal-10 and self.index<min(self.contact+self.stroke_steps,len(self.path)-1):
                self.index += 1
                return 'compress'
        return 'maintain'


def trial(bus, grip, prepare, seconds, log, move_cap=CAP, hold_cap=CAP):
    if not 1 <= move_cap <= CAP or not move_cap <= hold_cap <= 300:
        raise ValueError('运动上限 1–200‰，保持上限不低于运动且不超过 300‰')
    cap = move_cap

    def set_cap(value):
        nonlocal cap
        bus.sync(48, dict.fromkeys(IDS,struct.pack('<H',value)))
        readback = snapshot(bus)
        if any(a['torque']!=value for a in readback.values()):
            raise BusError('转矩限制未生效')
        if value != cap:
            validate(readback,target,previous,value)
        cap = value

    original = snapshot(bus)
    validate(original)
    home = {i:a['position'] for i,a in original.items()}
    ready = grip.path[0]
    # Preparation is an empty-fixture reposition only.
    refs = json.loads((ROOT/'joint_reference.json').read_text())['servos']
    for i,q in home.items():
        span = refs[str(i)]['travel_ticks']
        if not span['min']<=q<=span['max'] or abs(q-ready[i])>(100 if prepare else 6):
            raise BusError(f'ID {i} 起点不合适，请先检查空载预备姿态')
    time.sleep(.15)
    stable = snapshot(bus)
    validate(stable)
    if any(abs(stable[i]['position']-home[i])>1 for i in IDS):
        raise BusError('起点未稳定')
    log['before'] = original
    previous = stable
    target = home
    start = time.monotonic()
    def tick(next_target, phase):
        nonlocal previous,target
        if time.monotonic()-start>22:
            raise BusError('总时长超限')
        if any(abs(target[i]-next_target[i])>2 for i in IDS):
            raise BusError('指令跳变')
        if next_target!=target:
            send(bus,next_target)
            target=next_target
        time.sleep(PERIOD)
        s=snapshot(bus)
        now=time.monotonic()-start
        rows=log['rows']
        if rows and now-rows[-1][0]>.12:
            raise BusError('反馈超时')
        rows.append([now,phase,grip.index,s])
        validate(s,target,previous,cap)
        previous=s
        return s

    def ramp(dest):
        first=target
        steps=max(1,max(abs(first[i]-dest[i]) for i in IDS))
        for n in range(1,steps+1):
            tick({i:round(first[i]+(dest[i]-first[i])*n/steps) for i in IDS},'reposition')

    try:
        set_cap(move_cap)
        send(bus,home)
        if any(a['target']!=home[i] for i,a in snapshot(bus).items()):
            raise BusError('起点回读失败')
        bus.sync(40,dict.fromkeys(IDS,b'\x01'))
        tick(home,'start')
        ramp(ready)
        if prepare:
            return 'prepared'
        phase='settling'
        end=None
        while end is None or time.monotonic()<end:
            s=tick(grip.path[grip.index],phase)
            phase=grip.step(s)
            if phase=='no_contact':
                break
            if phase=='contact':
                if hold_cap != cap:
                    set_cap(hold_cap)
                end=time.monotonic()+seconds
        if cap != move_cap:
            set_cap(move_cap)
        ramp(ready)
        return 'contact_detected' if end else 'no_contact'
    finally:
        bus.sync(40,dict.fromkeys(IDS,b'\0'))
        time.sleep(.06)
        if any(a['enabled'] for a in snapshot(bus).values()):
            raise BusError('卸力未确认，请断电')
        bus.sync(48,{i:struct.pack('<H',a['torque']) for i,a in original.items()})
        time.sleep(.05)
        log['after']=snapshot(bus)
        if any(a['enabled'] or a['torque']!=original[i]['torque'] for i,a in log['after'].items()):
            raise BusError('结束状态异常，请断电')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--prepare',action='store_true',help='空载预备后卸力')
    group.add_argument('--grasp',action='store_true',help='短时夹持有独立支撑的海绵')
    parser.add_argument('--width',type=float,required=True,help='未压缩厚度 mm')
    parser.add_argument('--tilt',type=int,default=10)
    parser.add_argument('--strength',type=float,default=.5,help='相对负载设定 0–1，非牛顿')
    parser.add_argument('--move-torque',type=int,default=CAP,help='运动转矩上限，千分比')
    parser.add_argument('--hold-torque',type=int,default=CAP,help='双侧接触后转矩上限，千分比')
    parser.add_argument('--compression-mm',type=float,default=1.5,help='接触后的附加指令行程上限，0–2 mm')
    parser.add_argument('--seconds',type=float,default=3)
    parser.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    if not 1<=args.seconds<=5:
        parser.error('保持时间 1–5 秒')
    if not 1 <= args.move_torque <= CAP or not args.move_torque <= args.hold_torque <= 300:
        parser.error('请检查运动和保持转矩上限')
    grip=Grip(plan(args.width,args.tilt),args.strength,args.compression_mm)
    print('预备开口 mm',args.width+4,'最小指令开口 mm',max(10,args.width-5),
          '肩轴负载目标（原始值）',grip.goal,'预备计数',grip.path[0])
    if not args.execute:
        print('仅预览，未连接串口')
        return
    log=dict(options=vars(args),rows=[])
    path=ROOT/f'grip-{time.time_ns()}.json'
    with path.open('x') as out:
        try:
            with HlsBus(DEFAULT_PORT,1000000) as bus:
                bus.timeout=.035
                log['result']=trial(bus,grip,args.prepare,args.seconds,log,args.move_torque,args.hold_torque)
                print(log['result'])
        finally:
            json.dump(log,out)
            print(path)


if __name__=='__main__':
    from impedance import stop
    signal.signal(signal.SIGTERM,stop)
    try:
        main()
    except (ValueError,BusError) as exc:
        raise SystemExit(str(exc))
