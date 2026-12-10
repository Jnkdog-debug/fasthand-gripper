"""Feedback-controlled HD-1910 mode-4 motion with volatile multi-turn settings."""

import json
import math
from pathlib import Path
import struct
import threading
import time

from calibrate import DEFAULT_PORT
from gripper import DEG, comfortable, load
from hls_bus import BusError, HlsBus


def encoded_position(position):
    if not isinstance(position, int) or abs(position) > 32767:
        raise ValueError("目标位置超出协议计数范围")
    return struct.pack("<H", abs(position) | (0x8000 if position < 0 else 0))


class Controller:
    def __init__(self, config, port=DEFAULT_PORT, baud=1000000):
        self.config, self.port, self.baud = Path(config), port, baud
        self.reference = self.config.with_name("joint_reference.json")
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.motion = threading.Lock()
        self.state = {"running": False, "message": "等待实机指令", "positions": {}}
        self.worker = None

    def status(self):
        with self.lock:
            return dict(self.state)

    def update(self, **values):
        with self.lock:
            self.state.update(values)

    def stop(self):
        self.stop_event.set()
        self.update(message="正在停止并卸力")
        if not self.motion.locked():
            with self.motion:
                with HlsBus(self.port, self.baud) as bus:
                    ids = [int(pid) for pid in load(self.config)["servos"]]
                    bus.sync(40, {pid: b"\x00" for pid in ids})
                    if any(bus.read(pid, 40, 1) != b"\x00" for pid in ids):
                        raise BusError("卸力状态未确认")
                self.update(message="四轴已卸力")

    def reference_entries(self, records):
        """Per-servo URDF-zero offsets and measured travel, keyed by servo ID."""
        if not self.reference.exists():
            raise ValueError("平行模式需要 joint_reference.json，请先记录 URDF 零姿态")
        reference = json.loads(self.reference.read_text(encoding="utf-8"))
        if reference.get("schema") != 1 or reference.get("hardware_zero") != "mechanical_open":
            raise ValueError("姿态参考文件格式无效")
        entries = {int(pid): entry for pid, entry in reference["servos"].items()}
        if set(entries) != set(records):
            raise ValueError("姿态参考文件需要四个关节")
        for pid, record in records.items():
            if entries[pid].get("role") != record.get("role"):
                raise ValueError("姿态参考文件的关节映射不符")
        return entries

    @staticmethod
    def check_reference(pid, entry, target, label="目标"):
        if not isinstance(target, int) or not 0 <= target <= 32767:
            raise ValueError(f"ID {pid} {label} {target} 超出编码器计数范围")

    def start(self, result, speed=5., reference=False, native=False,
              torque=200, servo_speed=3400):
        if not self.motion.acquire(blocking=False):
            raise ValueError("正在运动，可先按停止")
        self.stop_event.clear()
        self.update(running=True, message="正在执行夹持距离")

        def work():
            try:
                outcome = self.move({servo["id"]: servo["encoder_ticks"] for servo in result["servos"]}, speed,
                                    reference=reference, native=native,
                                    torque=torque, servo_speed=servo_speed)
                self.update(message="已接触并保持转矩" if outcome == "contact" else "四轴到位，保持位置")
            except (BusError, OSError, ValueError) as exc:
                self.update(message=str(exc))
            finally:
                self.update(running=False)
                self.motion.release()
        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def move(self, targets, speed=5., release=False, reference=False, native=False,
             torque=200, servo_speed=3400):
        if not math.isfinite(speed) or not 0 < speed <= 1000:
            raise ValueError("运动速度需为正数（°/s），上限 1000")
        if not isinstance(torque, int) or not 1 <= torque <= 1000:
            raise ValueError("转矩限制需在 1–1000（1000 = 100%）")
        if not isinstance(servo_speed, int) or not 1 <= servo_speed <= 32767:
            raise ValueError("舵机速度值需在 1–32767")
        profile = load(self.config)
        if not reference and profile.get("hardware_zero_pending"):
            raise ValueError("硬件已在机械张开限位重新标零，请先更新姿态参考及实测行程")
        records = {int(pid): record for pid, record in profile["servos"].items()}
        if set(targets) != set(records):
            raise ValueError("运动目标需包含四个已校准 ID")
        entries = self.reference_entries(records) if reference else None
        for pid, target in targets.items():
            encoded_position(target)
            if entries is not None:
                self.check_reference(pid, entries[pid], target)
                continue
            record = records[pid]
            angle = (target - record["zero_ticks"]) * record["sign"] * DEG
            lower, upper = record["range_deg"]
            if not lower - 1 <= angle <= upper + 1:
                raise ValueError(f"ID {pid} 目标 {angle:.2f}° 超出已实测行程")
        with HlsBus(self.port, self.baud) as bus:
            originals = {}
            success = False
            outcome = None
            try:
                # Validate every drive before changing any volatile setting.
                for pid, record in records.items():
                    settings = bus.settings(pid)
                    expected = dict(record["identity"])
                    expected["range"] = settings["range"]
                    if settings != expected or settings["mode"] != 4:
                        raise BusError(f"ID {pid} 的型号或位置模式已改变")
                    if bus.read(pid, 55, 1) != b"\x01":
                        raise BusError(f"ID {pid} EEPROM 锁未开启，请在调试工具中锁定")
                    if not bus.read(pid, 18, 1)[0] & 16:
                        raise BusError(f"ID {pid} 需要全角度位置反馈")
                    if settings["secondary_id"] in set(records) - {pid}:
                        raise BusError("舵机副 ID 与主 ID 重合")
                    originals[pid] = {"limits": struct.pack("<HH", *settings["range"]),
                                      "torque": bus.read(pid, 48, 2)}
                states = {pid: bus.state(pid, diagnostic=True) for pid in records}
                comfortable(states)
                start = {pid: state.position for pid, state in states.items()}
                for pid, raw in start.items():
                    if entries is not None:
                        try:
                            self.check_reference(pid, entries[pid], raw, "当前姿态")
                        except ValueError as exc:
                            raise BusError(f"{exc}，请先核对 URDF 零姿态与内限位") from None
                        continue
                    record = records[pid]
                    angle = (raw - record["zero_ticks"]) * record["sign"] * DEG
                    lower, upper = record["range_deg"]
                    if not lower - 1 <= angle <= upper + 1:
                        raise BusError(f"ID {pid} 当前姿态与已记录行程不符，请在校准面板核对零位")
                # Keep EEPROM locked. These changes take effect in RAM only.
                bus.sync(48, {pid: struct.pack("<H", torque) for pid in records})
                bus.sync(9, {pid: b"\x00" * 4 for pid in records})
                for pid in records:
                    if bus.read(pid, 9, 4) != b"\x00" * 4:
                        raise BusError(f"ID {pid} 临时多圈设置未生效")
                if self.stop_event.is_set():
                    raise BusError("已停止")
                bus.sync(42, {pid: encoded_position(raw) for pid, raw in start.items()})
                bus.sync(40, {pid: b"\x01" for pid in records})
                self.update(positions=start)
                if native:
                    # HLS WritePosEx block: acc, position, torque and speed in one packet.
                    bus.sync(41, {pid: bytes((0,)) + encoded_position(target)
                                  + struct.pack("<HH", torque, servo_speed)
                                  for pid, target in targets.items()})
                    deadline = time.monotonic() + 5
                    history = []
                    while time.monotonic() < deadline:
                        if self.stop_event.is_set():
                            raise BusError("已停止并卸力")
                        states = {pid: bus.state(pid, diagnostic=True) for pid in records}
                        comfortable(states)
                        self.update(positions={pid: state.position for pid, state in states.items()})
                        if all(abs(states[pid].position - targets[pid]) * DEG <= 1.5 for pid in records):
                            success = True
                            break
                        now = time.monotonic()
                        positions = {pid: states[pid].position for pid in records}
                        history.append((now, positions))
                        while now - history[0][0] > .4:
                            history.pop(0)
                        if len(history) > 5 and all(
                                abs(positions[pid] - history[0][1][pid]) <= 2 for pid in records):
                            # Contact reached: keep pushing at the motion torque.
                            outcome, success = "contact", True
                            break
                        time.sleep(.02)
                    else:
                        # Not fully there but still trying: hold with the motion torque.
                        outcome, success = "contact", True
                else:
                    steps = max(1, math.ceil(max(abs(targets[p] - start[p]) for p in records) * DEG / (speed * .08)))
                    previous = start
                    for index in range(steps + 1):
                        if self.stop_event.is_set():
                            raise BusError("已停止并卸力")
                        states = {pid: bus.state(pid, diagnostic=True) for pid in records}
                        comfortable(states)
                        if any(abs(states[pid].position - previous[pid]) * DEG > 5 for pid in records):
                            raise BusError("跟踪偏差超过 5°，已停止")
                        self.update(positions={pid: state.position for pid, state in states.items()})
                        fraction = min(1., (index + 1) / steps)
                        previous = {pid: round(start[pid] + (targets[pid] - start[pid]) * fraction) for pid in records}
                        bus.sync(42, {pid: encoded_position(raw) for pid, raw in previous.items()})
                        time.sleep(.08)
                    deadline = time.monotonic() + 3
                    while time.monotonic() < deadline:
                        if self.stop_event.is_set():
                            raise BusError("已停止并卸力")
                        states = {pid: bus.state(pid, diagnostic=True) for pid in records}
                        comfortable(states)
                        self.update(positions={pid: state.position for pid, state in states.items()})
                        if all(abs(states[pid].position - targets[pid]) * DEG <= 1 for pid in records):
                            success = True
                            break
                        time.sleep(.08)
                if not success:
                    raise BusError("四轴到位超时")
            finally:
                if not success or release:
                    bus.sync(40, {pid: b"\x00" for pid in records})
                    # Restore original limits after output is confirmed disabled.
                    if all(bus.read(pid, 40, 1) == b"\x00" for pid in records):
                        for pid, original in originals.items():
                            bus.sync(9, {pid: original["limits"]})
                            bus.sync(48, {pid: original["torque"]})
                elif not native:
                    # Slow path: hold with the original limit. Native keeps the motion torque.
                    bus.sync(48, {pid: originals[pid]["torque"] for pid in records})
        return outcome
