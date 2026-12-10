"""Local browser panel for read-only, per-joint servo calibration."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import threading
import time
import webbrowser

from calibrate import DEFAULT_PORT, JOINTS, apply_layout
from gripper import DEG, BusError, HlsBus, comfortable, load, read_states, save


class Calibration:
    def __init__(self, config, port, baud):
        self.config, self.port, self.baud = config, port, baud
        self.lock = threading.Lock()
        self.states = {}
        self.positions = {}
        self.previous = {}
        self.baselines = {}
        self.last_read = 0
        self.paused = False
        self.error = ""

    def profile(self):
        profile = load(self.config)
        apply_layout(profile)
        return profile

    def snapshot(self):
        profile = self.profile()
        if not self.paused:
            try:
                with HlsBus(self.port, self.baud) as bus:
                    states = read_states(bus, JOINTS, diagnostic=True)
                for pid, state in states.items():
                    raw = state.position
                    previous = self.previous.get(pid, raw)
                    delta = raw - previous
                    if 0 <= raw < 4096 and 0 <= previous < 4096:
                        delta = (delta + 2048) % 4096 - 2048
                    self.positions[pid] = self.positions.get(pid, raw) + delta
                    self.previous[pid] = raw
                self.states = states
                self.last_read = time.monotonic()
                self.error = ""
            except (BusError, OSError, ValueError) as exc:
                self.error = str(exc)
        rows = []
        for pid, (_, label) in JOINTS.items():
            record = profile["servos"][str(pid)]
            position = self.positions.get(pid)
            delta = None if position is None else (position - record["zero_ticks"]) * DEG
            rows.append({
                "id": pid, "label": label, "zero": record["zero_ticks"],
                "raw": self.states[pid].position if pid in self.states else None,
                "angle": None if delta is None else delta * record.get("sign", 1),
                "sign": record.get("sign"), "range": record.get("range_deg"),
                "endpoints": record.get("calibration_endpoints", {}),
                "fault": self.states[pid].fault if pid in self.states else None,
            })
        return {"rows": rows, "error": self.error, "paused": self.paused,
                "port": self.port, "config": str(self.config)}

    def action(self, pid, action):
        if action == "pause":
            self.paused = not self.paused
            self.last_read = 0
            return "读取已暂停，串口已释放。" if self.paused else "已恢复读取。"
        if self.paused or self.error or time.monotonic() - self.last_read > 1.5:
            raise ValueError("请先恢复读取，等待读数更新后再记录")
        if pid not in JOINTS:
            raise ValueError("请选择一个关节")
        comfortable({pid: self.states[pid]})
        position = self.positions[pid]
        if action == "baseline":
            self.baselines[pid] = position
            return "起点已记录。将选中关节向内转动，再点“确认内收方向”。"
        profile = self.profile()
        record = profile["servos"][str(pid)]
        if action == "zero":
            record["zero_ticks"] = position
        elif action == "direction":
            if pid not in self.baselines:
                raise ValueError("先点击“记录方向起点”")
            delta = position - self.baselines[pid]
            if abs(delta) < 3:
                raise ValueError("选中关节变化小于 3 个计数，请再向内转动一点")
            record["sign"] = 1 if delta > 0 else -1
        elif action in ("endpoint_a", "endpoint_b"):
            record.setdefault("calibration_endpoints", {})[action[-1]] = position
        else:
            raise ValueError("未知操作")
        endpoints = record.get("calibration_endpoints", {})
        if len(endpoints) == 2 and "sign" in record:
            bounds = sorted((p - record["zero_ticks"]) * record["sign"] * DEG
                            for p in endpoints.values())
            if bounds[1] - bounds[0] < DEG:
                raise ValueError("两个端点相同，请把选中关节摆到另一个端点再记录")
            record["range_deg"] = bounds
        elif action in ("zero", "direction"):
            old = load(self.config)["servos"][str(pid)]
            if "range_deg" in old and "sign" in old and "sign" in record:
                raw = [old["zero_ticks"] + old["sign"] * angle / DEG for angle in old["range_deg"]]
                record["range_deg"] = sorted((p - record["zero_ticks"]) * record["sign"] * DEG for p in raw)
        save(profile, self.config)
        if action == "zero":
            self.baselines.pop(pid, None)
        return f"{JOINTS[pid][1]}已保存。"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().with_name("calibration.json"))
    parser.add_argument("--http-port", type=int, default=8766)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    model = Calibration(args.config, args.port, args.baud)
    model.profile()
    token = secrets.token_urlsafe(24)
    html = Path(__file__).with_name("calibration_panel.html").read_text().replace("__TOKEN__", token)

    class Handler(BaseHTTPRequestHandler):
        def reply(self, status, data, content_type="application/json"):
            encoded = data.encode() if isinstance(data, str) else json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type + "; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(encoded)

        def do_GET(self):
            if self.path == "/":
                self.reply(200, html, "text/html")
            elif self.path == "/state" and self.headers.get("X-Calibration-Token") == token:
                try:
                    with model.lock:
                        self.reply(200, model.snapshot())
                except (OSError, ValueError, KeyError) as exc:
                    self.reply(400, {"error": str(exc)})
            else:
                self.reply(404, {})

        def do_POST(self):
            if self.path != "/action" or self.headers.get("X-Calibration-Token") != token:
                self.reply(403, {})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024:
                    raise ValueError("请求长度无效")
                data = json.loads(self.rfile.read(length))
                with model.lock:
                    message = model.action(int(data.get("id", 0)), data["action"])
                self.reply(200, {"message": message})
            except (BusError, OSError, ValueError, KeyError, TypeError) as exc:
                self.reply(400, {"error": str(exc)})

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"夹爪校准面板  {url}\n按 Ctrl+C 退出。", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
