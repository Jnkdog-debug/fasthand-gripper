"""Record URDF straight-pose readings after hardware zeroing at mechanical open."""

import argparse
from pathlib import Path
from statistics import median
import time

from calibrate import DEFAULT_PORT, JOINTS
from gripper import comfortable, read_states, save
from hls_bus import HlsBus, BusError


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().with_name("joint_reference.json"))
    args = parser.parse_args()
    print("适用前提：四轴已在完全张开的机械限位标为 0，读数增加为内收。")
    print("现在把两侧手指摆到 URDF 的直伸零姿态：近节朝向夹持前方，末节沿近节方向伸出。")
    print("摆好后关闭调试工具串口，再回到这里。")
    if input("确认姿态后输入 RECORD 读取，其他输入退出 > ").strip() != "RECORD":
        return
    readings = []
    with HlsBus(args.port, args.baud) as bus:
        for _ in range(5):
            states = read_states(bus, JOINTS, diagnostic=True)
            comfortable(states)
            readings.append(states)
            time.sleep(.08)
    servos = {}
    for pid, (role, label) in JOINTS.items():
        values = [states[pid].position for states in readings]
        if max(values) - min(values) > 8:
            raise ValueError(f"{label}仍在变化，请保持姿态再读")
        raw = int(median(values))
        if raw < 0:
            raise ValueError(f"{label}读数为负，请核对是否已经在机械张开限位标零")
        servos[str(pid)] = {"role": role, "urdf_zero_ticks": raw}
        print(label, "ID", pid, "URDF 零姿态对应舵机计数", raw)
    if input("输入 SAVE 保存这次姿态参考 > ").strip() != "SAVE":
        return
    save({"schema": 1, "hardware_zero": "mechanical_open", "positive_direction": "inward",
          "servos": servos}, args.output)
    print("已保存", args.output)


if __name__ == "__main__":
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print("已退出。")
    except (BusError, OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from None
