"""Record the inward mechanical stop of each axis into joint_reference.json."""

import argparse
import json
from pathlib import Path
from statistics import median
import time

from calibrate import DEFAULT_PORT
from gripper import BusError, comfortable, read_states, save
from hls_bus import DEGREES_PER_TICK as DEG, HlsBus


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--reference", type=Path,
                        default=Path(__file__).resolve().with_name("joint_reference.json"))
    args = parser.parse_args()

    reference = json.loads(args.reference.read_text(encoding="utf-8"))
    if reference.get("schema") != 1 or reference.get("hardware_zero") != "mechanical_open":
        raise ValueError("姿态参考文件格式无效")
    ids = sorted(int(pid) for pid in reference["servos"])

    with HlsBus(args.port, args.baud) as bus:
        enabled = {pid: bus.read(pid, 40, 1)[0] for pid in ids}
    if any(enabled.values()):
        raise SystemExit("四轴仍有使能，先运行 gripper.py disable --execute-hls 卸力后再测")

    print("前提：四轴已卸力，手指可以从外部推动。")
    print("把两指向夹持中心按平行闭合方向推到底：肩读数增加、肘读数减小。")
    print("四轴都停稳并保持住以后再读取。")
    if input("确认已在机械内限位并保持，输入 RECORD 读取 > ").strip() != "RECORD":
        return

    readings = []
    with HlsBus(args.port, args.baud) as bus:
        for _ in range(5):
            states = read_states(bus, ids, diagnostic=True)
            comfortable(states)
            readings.append(states)
            time.sleep(.08)

    print()
    print("关节            ID   直伸参考   内限位读数   相对直伸")
    for pid in ids:
        values = [states[pid].position for states in readings]
        if max(values) - min(values) > 8:
            raise ValueError(f"ID {pid} 仍在移动，请保持姿态再读")
        raw = int(median(values))
        entry = reference["servos"][str(pid)]
        straight = entry["urdf_zero_ticks"]
        if entry["role"].endswith("shoulder"):
            if raw <= straight:
                raise ValueError(f"ID {pid} 肩读数 {raw} 没有超过直伸参考 {straight}，"
                                 "请核对是否按平行闭合方向推到内限位")
            entry["travel_ticks"] = {"min": 0, "max": raw}
        else:
            if raw >= straight:
                raise ValueError(f"ID {pid} 肘读数 {raw} 没有小于直伸参考 {straight}，"
                                 "请核对是否按平行闭合方向推到底（肩加角、肘减角）")
            entry["travel_ticks"] = {"min": raw, "max": straight}
        print(f"{entry['role']:<15} {pid:<4} {straight:>10} {raw:>12} "
              f"{(raw - straight) * DEG:>9.2f}°")

    save(reference, args.reference)
    print(f"\n已保存 {args.reference}")

    from gripper_width import Kinematics

    model = Kinematics(args.reference.parent.parent / "URDF/fasthand_fr3_description/urdf/fasthand_fr3.urdf",
                       args.reference.with_name("calibration.json"), args.reference)
    feasible = []
    for step in range(0, 172):
        width = step / 2
        try:
            result = model.parallel(width)
        except ValueError:
            continue
        if result["hardware_targets_ready"]:
            feasible.append(width)
    if feasible:
        print(f"当前内限位下可执行的平行间距：{min(feasible):.1f}–{max(feasible):.1f} mm")
    else:
        print("当前内限位下没有可执行的平行间距，请检查读数。")


if __name__ == "__main__":
    try:
        main()
    except (BusError, OSError, ValueError, KeyError) as exc:
        raise SystemExit(str(exc)) from None
    except (EOFError, KeyboardInterrupt):
        print("已退出，未保存。")
