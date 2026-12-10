""" Commission four HD-1910 servos and command mirrored joint positions. """
import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
from statistics import median
import struct
from tempfile import NamedTemporaryFile
import time

from hls_bus import BusError, DEGREES_PER_TICK as DEG, HlsBus, TICKS

ROLES = ("left_shoulder", "right_shoulder", "left_elbow", "right_elbow")
PERIOD = 0.1
TRACKING_DEG = 4.0
SAFETY_TORQUE_PERMILLE = 250


def save(calibration, filename):
    filename.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", dir=filename.parent, delete=False, encoding="utf-8") as stream:
        temporary = stream.name
        json.dump(calibration, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, filename)


def load(filename):
    profile = json.loads(filename.read_text(encoding="utf-8"))
    if profile["schema"] != 1:
        raise ValueError("不支持此校准文件版本")
    if (len(profile["servos"]) != 4 or
            any(str(int(pid)) != pid or not 0 <= int(pid) <= 253 for pid in profile["servos"])):
        raise ValueError("校准需要四个不同的主 ID")
    roles = [servo.get("role") for servo in profile["servos"].values() if servo.get("role") is not None]
    if set(roles) - set(ROLES) or len(roles) != len(set(roles)):
        raise ValueError("关节映射有重复或未知关节")
    for servo in profile["servos"].values():
        if not isinstance(servo["zero_ticks"], int) or not -32767 <= servo["zero_ticks"] <= 32767:
            raise ValueError("软件零位必须是有效的位置计数整数")
        if "sign" in servo and (not servo.get("role") or servo["sign"] not in (-1, 1)):
            raise ValueError("方向必须绑定到已知关节，且为 +1 或 −1")
        if "range_deg" in servo:
            lower, upper = servo["range_deg"]
            if not all(math.isfinite(x) for x in (lower, upper)) or lower >= upper:
                raise ValueError("软件行程必须为从小到大排列的有限角度")
    return profile


def read_states(bus, ids, *, diagnostic=False):
    return {pid: bus.state(pid, diagnostic=diagnostic) for pid in ids}


def comfortable(states):
    fault = [f"{pid}:0x{s.fault:02x}" for pid, s in states.items() if s.fault]
    if fault:
        raise BusError("舵机报告故障 " + " ".join(fault))


def zero(bus, ids):
    settings = {pid: bus.settings(pid) for pid in ids}
    samples = []
    for _ in range(5):
        current = read_states(bus, ids, diagnostic=True)
        comfortable(current)
        samples.append(current)
        time.sleep(.08)
    records = {}
    for pid in ids:
        choices = [sample[pid].position for sample in samples]
        if max(choices)-min(choices) > 4:
            raise BusError(f"ID {pid} 在采零时移动或跨编码器边界 {choices}")
        cfg = settings[pid]
        low, high = cfg["range"]
        if cfg["resolution"] != 1 or not 0 <= low < high < 4096:
            raise BusError(f"ID {pid} 采零需要单圈配置和分辨率 1，读得 {cfg}")
        records[str(pid)] = {"zero_ticks": int(median(choices)), "identity": cfg}
    return {"schema": 1, "servos": records}


def identify(profile, states, role, *, baseline=None):
    # Direction probing uses the shortest displacement, including across the encoder seam.
    # Motion targets still use absolute position and the configured hardware limits.
    half_turn = TICKS // 2
    distances = {}
    for pid, state in states.items():
        origin = profile["servos"][str(pid)]["zero_ticks"] if baseline is None else baseline[pid].position
        distances[pid] = (state.position - origin + half_turn) % TICKS - half_turn
    changed = [pid for pid, ticks in distances.items() if abs(ticks) >= 10]
    if len(changed) != 1 or any(abs(value) > 5 for pid, value in distances.items() if pid not in changed):
        raise ValueError(f"请只向内转动待辨识关节。四轴变化量（计数）：{distances}")
    pid, = changed
    record = profile["servos"][str(pid)]
    if record.get("role") not in (None, role):
        raise ValueError(f"实际变化的是 ID {pid}（{record['role']}），四轴变化量（计数）：{distances}")
    if any(s.get("role") == role and int(key) != pid for key, s in profile["servos"].items()):
        raise ValueError(f"{role} 已绑定其他 ID")
    sign = 1 if distances[pid] > 0 else -1
    if record.get("sign") != sign:
        record.pop("range_deg", None)
    record.update(role=role, sign=sign)
    return pid, sign


def angles(profile, states):
    return {s["role"]: (states[int(pid)].position - s["zero_ticks"]) * s["sign"] * DEG
            for pid, s in profile["servos"].items()
            if "sign" in s and 0 <= states[int(pid)].position < TICKS}


def degrees_to_raw(servo, angle, require_range):
    if not math.isfinite(angle):
        raise ValueError("角度需要为有限数值")
    if "sign" not in servo:
        raise ValueError(f"先辨识 {servo['role']} 的内收方向")
    bounds = servo.get("range_deg")
    if require_range and bounds is None:
        raise ValueError(f"先记录 {servo['role']} 实测行程")
    if bounds and not bounds[0] <= angle <= bounds[1]:
        raise ValueError(f"{servo['role']} 的目标 {angle:g}° 超过实测行程 {bounds}")
    target = servo["zero_ticks"] + servo["sign"] * round(angle / DEG)
    low, high = servo["identity"]["range"]
    if not low <= target <= high:
        raise ValueError(f"{servo['role']} 的目标 {target} 超出舵机硬件范围 {low}–{high} 或跨编码器接缝")
    return target


def symmetric(profile, shoulder, elbow, require_range=False):
    servos = profile["servos"]
    if Counter(s.get("role") for s in servos.values()) != Counter(ROLES):
        raise ValueError("需要完成四个关节的辨识")
    return {int(pid): degrees_to_raw(s, shoulder if s["role"].endswith("shoulder") else elbow, require_range)
            for pid, s in servos.items()}


def preflight(bus, profile):
    for key, record in profile["servos"].items():
        pid = int(key)
        if bus.settings(pid) != record["identity"]:
            raise BusError(f"ID {pid} 的固件／模式或角度设置与采零时不同")
    # A secondary address can also receive writes, so it must not equal another drive's primary address.
    ids = {int(pid) for pid in profile["servos"]}
    for key, record in profile["servos"].items():
        if record["identity"]["secondary_id"] in ids - {int(key)}:
            raise BusError(f"ID {key} 的副 ID 与另一主 ID 重合，请先在调试工具里核对")


def execute(bus, profile, target, speed, enable):
    if profile.get("hardware_zero_pending"):
        raise ValueError("硬件已在机械张开限位重新标零，请先更新姿态参考及实测行程")
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError("速度必须为正数")
    native_speed = max(1, round(speed / (.732 * 6)))
    if native_speed > 32767:
        raise ValueError("速度超出寄存器范围")
    preflight(bus, profile)
    modes = {record["identity"]["mode"] for record in profile["servos"].values()}
    if modes not in ({0}, {4}):
        raise BusError(f"四轴需要统一使用 HLS 位置模式 0 或纯位置模式 4，当前 {modes}")
    states = read_states(bus, target)
    comfortable(states)
    start = {pid: s.position for pid, s in states.items()}
    mode = {pid: bus.read(pid, 40, 1)[0] for pid in target}
    if modes == {4}:
        def send(goals):
            bus.sync(42, {pid: struct.pack("<H", raw) for pid, raw in goals.items()})
    else:
        registers = {pid: struct.unpack("<HHH", bus.read(pid, 44, 6)) for pid in target}
        current = {pid: fields[0] for pid, fields in registers.items()}
        if any(not 0 < x <= 2047 for x in current.values()):
            raise BusError(f"目标限流寄存器不在已知的正值区间 {current}")
        torque = {pid: min(SAFETY_TORQUE_PERMILLE, fields[2]) for pid, fields in registers.items()}
        if any(value <= 0 for value in torque.values()):
            raise BusError("至少一个舵机的转矩限制为零")

        def send(goals):
            bus.target(goals, 10, native_speed, current, torque)
    if enable:
        if any(value not in (0, 1) for value in mode.values()) or len(set(mode.values())) != 1:
            raise BusError(f"使能状态应一致且为位置模式的开／关状态 {mode}")
        if mode[next(iter(mode))] == 1:
            print("四轴已使能")
            return
        if any(abs(start[pid]-target[pid]) * DEG > 2 for pid in target):
            raise BusError("使能前将四轴摆回软件零位附近")
        # Some HLS firmwares enable output when accepting a goal position.
        # The first target must already be safe even while torque is off.
        send(start)
        for pid, raw in start.items():
            if int.from_bytes(bus.read(pid, 42, 2), "little") != raw:
                raise BusError(f"ID {pid} 保持位置未写入，停止使能")
        reply = {bus.read(pid, 40, 1) for pid in target}
        if reply == {b"\x00"}:
            bus.sync(40, {pid: b"\x01" for pid in target})
        if any(bus.read(pid, 40, 1) != b"\x01" for pid in target):
            raise BusError("四轴使能回读不一致")
        print("四轴已使能并保持各自当前位置")
        return
    if set(mode.values()) != {1}:
        raise BusError("四轴需要先使能")
    for key, servo in profile["servos"].items():
        present = (start[int(key)] - servo["zero_ticks"]) * servo["sign"] * DEG
        low, high = servo["range_deg"]
        if not low-DEG <= present <= high+DEG:
            raise BusError(f"{servo['role']} 当前位置 {present:.2f}° 超出记录行程")
    step_degrees = min(speed * PERIOD, 2.0)
    travel_degrees = max(abs(target[pid] - start[pid]) for pid in target) * DEG
    steps = max(1, math.ceil(travel_degrees / step_degrees))
    previous = start
    for i in range(1, steps+1):
        feedback = read_states(bus, target)
        comfortable(feedback)
        if any(abs(feedback[pid].position-previous[pid])*DEG > TRACKING_DEG for pid in target):
            raise BusError("跟踪偏差过大，停止下发后续目标")
        goal = {pid: round(start[pid]+(target[pid]-start[pid])*i/steps) for pid in target}
        send(goal)
        previous = goal
        time.sleep(PERIOD)
    deadline = time.monotonic()+2
    while time.monotonic() < deadline:
        feedback = read_states(bus, target)
        comfortable(feedback)
        if all(abs(feedback[pid].position-target[pid])*DEG <= 1.5 for pid in target):
            print(json.dumps(angles(profile, feedback), ensure_ascii=False, indent=2))
            return
        time.sleep(PERIOD)
    raise BusError("等待四轴到位超时，停止下发目标")


def parse():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port")
    p.add_argument("--baud", type=int, default=1_000_000)
    p.add_argument("--config", type=Path, default=Path("calibration.json"))
    commands = p.add_subparsers(dest="command", required=True)
    commands.add_parser("ports")
    for command in ("probe", "zero"):
        sub = commands.add_parser(command)
        sub.add_argument("--ids", type=int, nargs=4, required=True)
        if command == "zero":
            sub.add_argument("--overwrite", action="store_true")
    commands.add_parser("status")
    sub = commands.add_parser("identify")
    sub.add_argument("role", choices=ROLES)
    sub = commands.add_parser("limit")
    sub.add_argument("role", choices=ROLES)
    sub.add_argument("lower", type=float)
    sub.add_argument("upper", type=float)
    for command in ("move", "enable"):
        sub = commands.add_parser(command)
        if command == "move":
            sub.add_argument("--shoulder", type=float, required=True)
            sub.add_argument("--elbow", type=float, required=True)
        else:
            sub.set_defaults(shoulder=0.0, elbow=0.0)
        sub.add_argument("--speed", type=float, default=12.0, help="度/秒")
        sub.add_argument("--execute-hls", action="store_true", help="使用已核对的 HLS 寄存器实发")
    commands.add_parser("disable").add_argument("--execute-hls", action="store_true")
    return p.parse_args()


def main():
    a = parse()
    if a.command == "ports":
        from serial.tools.list_ports import comports

        for port in comports():
            print(port.device, port.description)
        return
    ids = getattr(a, "ids", None)
    if ids is not None:
        if len(set(ids)) != 4 or any(not 0 <= pid <= 253 for pid in ids):
            raise ValueError("请提供四个不同的主 ID（0–253）")
        if a.command == "zero" and a.config.exists() and not a.overwrite:
            raise ValueError("校准文件已存在。确需重新采零并清除旧映射时加 --overwrite")
    else:
        profile = load(a.config)
        ids = [int(pid) for pid in profile["servos"]]
    if a.command == "limit":
        matches = [s for s in profile["servos"].values() if s.get("role") == a.role]
        if not matches:
            raise ValueError(f"先辨识 {a.role}")
        record, = matches
        if not math.isfinite(a.lower) or not math.isfinite(a.upper) or not a.lower <= 0 <= a.upper or a.lower == a.upper:
            raise ValueError("下限和上限需有序并且包含 0°")
        check = {**record, "range_deg": [a.lower, a.upper]}
        degrees_to_raw(check, a.lower, True)
        degrees_to_raw(check, a.upper, True)
        record.update(range_deg=[a.lower, a.upper])
        save(profile, a.config)
        return
    if a.command in ("move", "enable"):
        target = symmetric(profile, a.shoulder, a.elbow, require_range=a.execute_hls and a.command == "move")
        print(json.dumps({"target_ticks": target, "execute": a.execute_hls}, ensure_ascii=False))
        if not a.execute_hls:
            return
    if a.command == "disable" and not a.execute_hls:
        print(json.dumps({"disable_ids": ids, "execute": False}))
        return
    if not a.port:
        raise ValueError("指定 --port，可先运行 ports")
    with HlsBus(a.port, a.baud) as bus:
        if a.command == "zero":
            save(zero(bus, ids), a.config)
            print(a.config.resolve())
        elif a.command == "probe":
            rows = {pid: {**bus.settings(pid), **asdict(bus.state(pid))} for pid in ids}
            print(json.dumps(rows, ensure_ascii=False, indent=2))
        elif a.command == "status":
            states = read_states(bus, ids, diagnostic=True)
            degrees = angles(profile, states)
            joint_state = {"name": [f"{name}_joint" for name in degrees],
                           "position": [math.radians(value) for value in degrees.values()]}
            print(json.dumps({"servos": {k: asdict(v) for k, v in states.items()},
                              "outside_single_turn": [k for k, v in states.items() if not 0 <= v.position < TICKS],
                              "degrees": degrees, "joint_state": joint_state}, ensure_ascii=False, indent=2))
        elif a.command == "identify":
            preflight(bus, profile)
            states = read_states(bus, ids, diagnostic=True)
            comfortable(states)
            print(a.role, identify(profile, states, a.role))
            save(profile, a.config)
        elif a.command == "disable":
            preflight(bus, profile)
            bus.sync(40, {pid: b"\x00" for pid in ids})
            if any(bus.read(pid, 40, 1) != b"\x00" for pid in ids):
                raise BusError("四轴卸力回读不一致")
            print("四轴已卸力")
        else:
            execute(bus, profile, target, a.speed, a.command == "enable")


if __name__ == "__main__":
    try:
        main()
    except (BusError, OSError, ValueError, KeyError) as exc:
        raise SystemExit(f"错误：{exc}") from None
    except KeyboardInterrupt:
        raise SystemExit("已中断，停止发送后续目标。")
