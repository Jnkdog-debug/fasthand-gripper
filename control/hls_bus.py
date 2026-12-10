"""FT-SCS half-duplex bus and the confirmed HLS register layout for commissioning."""
from dataclasses import dataclass
import struct
import time

TICKS = 4096
DEGREES_PER_TICK = 360 / TICKS
HEADER = b'\xff\xff'
READ, SYNC_WRITE = 0x02, 0x83
BROADCAST = 0xFE


class BusError(RuntimeError):
    pass


def packet(address, opcode, payload):
    body = bytes((address, len(payload) + 2, opcode)) + payload
    return HEADER + body + bytes((~sum(body) & 0xFF,))


@dataclass(frozen=True)
class ServoState:
    position: int
    voltage: float
    temperature: int
    fault: int


class HlsBus:
    def __init__(self, port, baud):
        import serial

        self.serial = serial.Serial(port, baud, timeout=0.015, write_timeout=0.2, exclusive=True)
        self.timeout = 0.18

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.serial.close()

    def _send(self, message):
        if self.serial.write(message) != len(message):
            raise BusError("串口未写完整帧")
        self.serial.flush()

    def read(self, address, register, size):
        self.serial.reset_input_buffer()
        request = packet(address, READ, bytes((register, size)))
        self._send(request)
        deadline = time.monotonic() + self.timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            buffer.extend(self.serial.read(max(1, min(self.serial.in_waiting, 64))))
            while len(buffer) >= 4:
                start = buffer.find(HEADER)
                if start < 0:
                    del buffer[:-1]
                    break
                if start:
                    del buffer[:start]
                if len(buffer) < 4:
                    break
                length = buffer[3]
                if not 2 <= length <= 64 or buffer[2] == 0xFF:
                    del buffer[0]
                    continue
                frame_size = length + 4
                if len(buffer) < frame_size:
                    break
                frame = bytes(buffer[:frame_size])
                del buffer[:frame_size]
                if frame == request or frame[2] != address or sum(frame[2:]) & 0xFF != 0xFF:
                    continue
                if frame[4]:
                    raise BusError(f"ID {address} 应答状态 0x{frame[4]:02x}")
                if length == size + 2:
                    return frame[5:-1]
        raise BusError(f"ID {address} 读取寄存器 {register} 超时")

    def state(self, address, *, diagnostic=False):
        data = self.read(address, 56, 10)
        encoded = int.from_bytes(data[:2], "little")
        position = -(encoded & 0x7FFF) if encoded & 0x8000 else encoded
        if not diagnostic and not 0 <= position < TICKS:
            raise BusError(f"ID {address} 位置读数 {position} 超出单圈 0–4095")
        return ServoState(position, data[6] / 10, data[7], data[9])

    def settings(self, address):
        version = self.read(address, 0, 5)
        identity = self.read(address, 5, 8)
        resolution, _, _, mode = self.read(address, 30, 4)
        low, high = struct.unpack("<HH", identity[4:8])
        if identity[0] != address or version[2] != 0:
            raise BusError(f"ID {address} 的主 ID 或字节序与 HLS 配置不符")
        return {
            "firmware": version.hex(), "secondary_id": identity[2], "range": [low, high],
            "resolution": resolution, "mode": mode,
        }

    def sync(self, register, payloads):
        size = len(next(iter(payloads.values())))
        if not size or any(len(data) != size for data in payloads.values()):
            raise ValueError("同步写的单轴尺寸需要一致")
        arguments = bytes((register, size)) + b"".join(bytes((pid,)) + data for pid, data in payloads.items())
        self.serial.reset_input_buffer()
        self._send(packet(BROADCAST, SYNC_WRITE, arguments))

    def target(self, targets, acceleration, speed, current_limits, torque):
        values = {pid: struct.pack("<BHHHH", acceleration, raw, current_limits[pid], speed, torque[pid])
                  for pid, raw in targets.items()}
        self.sync(41, values)
