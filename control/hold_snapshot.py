"""Read-only register snapshot. Keep ambiguous firmware fields raw."""
import json
import struct
from hls_bus import HlsBus
from calibrate import DEFAULT_PORT


def snapshot(bus):
    result = {}
    for i in range(1, 5):
        data = bus.read(i, 0, 40) + bus.read(i, 40, 31)
        def word(offset):
            return struct.unpack_from('<H', data, offset)[0]
        result[i] = dict(raw=data.hex(), limits=[word(9), word(11)], mode=data[33],
                         pdi=list(data[21:24]), deadband=list(data[26:28]),
                         enabled=data[40], acc=data[41], target=word(42), reg44=word(44),
                         speed=word(46), torque=word(48), position=word(56),
                         load_raw=word(60), voltage=data[62]/10, temperature=data[63],
                         fault=data[65], moving=data[66], current_raw=word(69))
    return result


if __name__ == '__main__':
    with HlsBus(DEFAULT_PORT, 1000000) as bus:
        print(json.dumps(snapshot(bus)))
