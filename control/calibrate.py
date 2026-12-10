"""Interactive, read-only commissioning for this four-servo gripper."""

import argparse
from pathlib import Path
from statistics import median
import sys
import time

from gripper import DEG, BusError, HlsBus, comfortable, load, preflight, read_states, save, zero

JOINTS = {
    2: ("left_shoulder", "左肩"),
    1: ("left_elbow", "左指"),
    3: ("right_shoulder", "右肩"),
    4: ("right_elbow", "右指"),
}
DEFAULT_PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B61032873-if00"


def apply_layout(profile):
    servos = profile["servos"]
    if set(servos) != {str(pid) for pid in JOINTS}:
        raise ValueError("本夹爪需要 ID 1、2、3、4 的零位记录")
    for pid, (role, _) in JOINTS.items():
        record = servos[str(pid)]
        if record.get("role") != role:
            record["role"] = role
            record.pop("sign", None)
            record.pop("range_deg", None)


def print_status(profile, states=None):
    print("关节   ID    零位   内收方向   行程(°)         当前")
    for pid, (_, label) in JOINTS.items():
        record = profile["servos"][str(pid)]
        sign = {1: "读数增加", -1: "读数减小"}.get(record.get("sign"), "待测")
        limits = record.get("range_deg")
        travel = f"{limits[0]:+.2f} ~ {limits[1]:+.2f}" if limits else "待测"
        current = ""
        if states:
            state = states[pid]
            delta = state.position - record["zero_ticks"]
            current = f"{state.position} (相对零位 {delta:+d} 计数)"
            low, high = record["identity"]["range"]
            if not low <= state.position <= high:
                current += "  超出当前指令范围"
            if state.fault:
                current += f"  故障 0x{state.fault:02x}"
        print(f"{label}   {pid}   {record['zero_ticks']:>5}   {sign:<8}   {travel:<15} {current}")


def select_joint():
    print("  ".join(f"{pid} {label}" for pid, (_, label) in JOINTS.items()))
    choice = input("输入关节 ID，回车返回 > ").strip()
    if not choice:
        return None
    if choice not in {str(pid) for pid in JOINTS}:
        raise ValueError("关节 ID 应为 1、2、3 或 4")
    return int(choice)


def ready(message):
    print(message)
    return input("关闭调试软件的串口后按回车读取，输入 q 返回 > ").strip().lower() != "q"


def measure_direction(args, profile, pid):
    role, label = JOINTS[pid]
    samples = []
    for message in (
        f"把{label}（ID {pid}）摆到便于往内转的起点，并让四轴停稳。",
        f"起点已记录。只将{label}（ID {pid}）向夹持中心转动一段可明显看见的角度，例如 10–20°。",
    ):
        if not ready(message):
            return
        with HlsBus(args.port, args.baud) as bus:
            preflight(bus, profile)
            states = read_states(bus, (pid,), diagnostic=True)
        comfortable(states)
        samples.append(states)
    baseline, positions = samples
    delta = (positions[pid].position - baseline[pid].position + 2048) % 4096 - 2048
    if abs(delta) < 3:
        raise ValueError("选中关节变化小于 3 个计数，请再向内转动一点")
    record = profile["servos"][str(pid)]
    sign = 1 if delta > 0 else -1
    if record.get("sign") != sign:
        record.pop("range_deg", None)
    record["sign"] = sign
    save(profile, args.config)
    print(f"已保存 {label}（ID {pid}）内收方向，读数{'增加' if sign > 0 else '减小'}。")


def sample_endpoint(args, profile, pid):
    with HlsBus(args.port, args.baud) as bus:
        preflight(bus, profile)
        positions = []
        for _ in range(3):
            states = read_states(bus, (pid,), diagnostic=True)
            comfortable(states)
            positions.append(states[pid].position)
            time.sleep(.08)
    if max(positions) - min(positions) > 4:
        raise ValueError("三次读数偏差过大，请保持端点姿态再测")
    return int(median(positions))


def measure_travel(args, profile, pid):
    record = profile["servos"][str(pid)]
    _, label = JOINTS[pid]
    if "sign" not in record:
        raise ValueError(f"先确认{label}的内收方向")
    endpoints = []
    for direction in ("外展", "内收"):
        if not ready(f"把{label}（ID {pid}）摆到实际试过的{direction}端点。单向行程可把另一端留在零位。"):
            return
        delta = sample_endpoint(args, profile, pid) - record["zero_ticks"]
        endpoints.append(0 if abs(delta) <= 4 else delta * record["sign"])
    lower, upper = endpoints
    lower, upper = sorted(endpoints)
    if upper - lower < 1:
        raise ValueError("两个端点相同，请摆到另一个端点再读取")
    record["range_deg"] = [round(lower * DEG, 4), round(upper * DEG, 4)]
    save(profile, args.config)
    print(f"已保存 {label}（ID {pid}）实测行程 {lower * DEG:+.2f}° 到 {upper * DEG:+.2f}°。")
    low, high = sorted((tick - record["zero_ticks"]) * record["sign"]
                       for tick in record["identity"]["range"])
    if lower < low or upper > high:
        print(f"实测端点超出当前舵机指令范围 {low * DEG:+.2f}° 到 {high * DEG:+.2f}°。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT, help="USB 串口路径，默认使用本机夹爪转接板")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().with_name("calibration.json"))
    args = parser.parse_args()

    print(f"FastHand 校准   {args.port} @ {args.baud}   {args.config}")
    print("只读舵机位置。每次读完即释放串口，可以切回调试工具。")
    if args.config.exists():
        profile = load(args.config)
        apply_layout(profile)
        print_status(profile)
    else:
        print("首次使用请从 2 采集软件零位。")
    while True:
        command = input("\n1 查看状态   2 采零   3 测内收方向   4 测实际行程   q 退出 > ").strip().lower()
        if command == "q":
            return
        try:
            if command == "2":
                if args.config.exists() and input("重采会清除方向和行程，输入 ZERO 确认 > ") != "ZERO":
                    continue
                if ready("把四轴摆在要作为软件零位的姿态，静止并保持。"):
                    with HlsBus(args.port, args.baud) as bus:
                        profile = zero(bus, JOINTS)
                    apply_layout(profile)
                    save(profile, args.config)
                    print_status(profile)
                continue
            if command not in ("1", "3", "4"):
                continue
            profile = load(args.config)
            apply_layout(profile)
            if command == "1":
                with HlsBus(args.port, args.baud) as bus:
                    states = read_states(bus, JOINTS, diagnostic=True)
                print_status(profile, states)
            elif (pid := select_joint()) is not None:
                if command == "3":
                    measure_direction(args, profile, pid)
                else:
                    measure_travel(args, profile, pid)
        except (BusError, OSError, ValueError, KeyError) as exc:
            print(f"读取或校准失败，保留原记录：{exc}")


if __name__ == "__main__":
    try:
        if "--cli" in sys.argv:
            sys.argv.remove("--cli")
            main()
        else:
            from calibration_panel import main as open_panel
            open_panel()
    except (EOFError, KeyboardInterrupt):
        print("\n校准退出。")
    except (OSError, ValueError, KeyError) as exc:
        raise SystemExit(f"错误：{exc}") from None
