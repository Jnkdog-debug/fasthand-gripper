"""URDF-based symmetric gripper aperture preview, in millimetres and degrees."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import secrets
import signal
from urllib.parse import parse_qs, urlsplit
import webbrowser
import xml.etree.ElementTree as ET

from gripper import DEG, load
from servo_control import Controller
from calibrate import DEFAULT_PORT
from hls_bus import BusError

DEFAULT_URDF = Path(__file__).resolve().parent.parent / "URDF/fasthand_fr3_description/urdf/fasthand_fr3.urdf"


class Kinematics:
    def __init__(self, urdf, calibration, reference=None):
        self.urdf, self.config = Path(urdf), Path(calibration)
        self.reference = Path(reference) if reference else self.config.with_name("joint_reference.json")
        document = ET.parse(self.urdf)
        self.chains = {}
        for side, axis in (("left", "0 1 0"), ("right", "0 -1 0")):
            names = (f"{side}_shoulder_joint", f"{side}_elbow_joint", f"{side}_fingertip_fixed")
            chain = []
            for index, name in enumerate(names):
                joint = document.find(f"joint[@name='{name}']")
                if joint is None:
                    raise ValueError(f"URDF 缺少 {name}")
                origin = joint.find("origin")
                if origin is None or any(float(n) != 0 for n in origin.get("rpy", "0 0 0").split()):
                    raise ValueError("此求解器要求当前夹爪的平面关节结构")
                if index < 2 and [float(n) for n in joint.find("axis").get("xyz").split()] != [float(n) for n in axis.split()]:
                    raise ValueError(f"{name} 的轴与当前平面机构不一致")
                chain.append(tuple(float(n) * 1000 for n in origin.get("xyz").split()))
            self.chains[side] = chain

    def forward(self, shoulder, elbow):
        result = {}
        for side, sign in (("left", 1), ("right", -1)):
            xyz = [0., 0., 0.]
            rotation = 0.
            points = []
            for translation, angle in zip(self.chains[side], (shoulder, elbow, 0)):
                x, y, z = translation
                xyz = [xyz[0] + math.cos(rotation) * x + math.sin(rotation) * z,
                       xyz[1] + y,
                       xyz[2] - math.sin(rotation) * x + math.cos(rotation) * z]
                points.append(xyz[:])
                rotation += sign * math.radians(angle)
            result[side] = points
        return result

    def gap(self, shoulder, elbow, contact_offset):
        points = self.forward(shoulder, elbow)
        return points["right"][-1][0] - points["left"][-1][0] - 2 * contact_offset

    def parallel_faces(self, points, tilt=0.):
        """Short10 ID63p3, 31 x 25 mm pads in distal XZ (mm), from STEP.
        Rotate pads by the summed joint angles. Compare at common Z.
        """
        local = {"left": ((10.265878, 19.803720), (10.753026, 44.798973)),
                 "right": ((-9.730325, 20.193439), (-9.243176, 45.188692))}
        if self.urdf.resolve() != DEFAULT_URDF.resolve():
            return {}
        faces = {}
        for side, ends in local.items():
            x0, _, z0 = points[side][1]
            angle = math.radians(tilt if side == "left" else -tilt)
            c, s = math.cos(angle), math.sin(angle)
            faces[side] = [[x0+c*x+s*z, z0-s*x+c*z] for x, z in ends]
        start = max(face[0][1] for face in faces.values())
        end = min(face[1][1] for face in faces.values())
        if start >= end:
            return {}

        def x_at(side, z):
            (x0,z0), (x1,z1) = faces[side]
            return x0 + (x1-x0)*(z-z0)/(z1-z0)

        widths = [x_at("right", z)-x_at("left", z) for z in (start,end)]
        return {"pad_edges_xz_mm": faces, "pad_gap_min_mm": min(widths),
                "pad_gap_max_mm": max(widths)}

    def parallel(self, width, contact_offset=0., *, reference_width=False, tilt=0.):
        if not 0 <= tilt <= 25 or (tilt and reference_width):
            raise ValueError("内倾角需在 0–25°，仅支持指面净距")
        if not all(math.isfinite(n) for n in (width, contact_offset)) or min(width, contact_offset) < 0:
            raise ValueError("距离和接触点补偿应为非负有限数值")
        if contact_offset and not reference_width:
            raise ValueError("平行净距已计入指面，旧补偿请配合 --reference-width 使用")

        def aperture(angle, inclination=tilt):
            if reference_width:
                return self.gap(angle, -angle, contact_offset)
            faces = self.parallel_faces(self.forward(angle, inclination-angle), inclination)
            if not faces:
                raise ValueError("当前模型缺少匹配的平行夹持面，请使用 --reference-width")
            return faces["pad_gap_min_mm"]

        lower = -40. if tilt else 0.
        maximum = min(65., aperture(lower)) if tilt else aperture(lower)
        minimum = max(0., aperture(90))
        if not minimum <= width <= maximum:
            raise ValueError(f"平行夹持的几何间距范围为 {minimum:.2f}–{maximum:.2f} mm")
        low, high = lower, 90.
        for _ in range(60):
            shoulder = (low + high) / 2
            if aperture(shoulder) > width:
                low = shoulder
            else:
                high = shoulder
        shoulder = (low + high) / 2
        reference = None
        if self.reference.exists():
            reference = json.loads(self.reference.read_text())
            if reference.get("schema") != 1 or reference.get("hardware_zero") != "mechanical_open":
                raise ValueError("URDF 姿态参考文件格式无效")
        servos = []
        travel_known = reference is not None
        for pid, role in ((1, "left_elbow"), (2, "left_shoulder"), (3, "right_shoulder"), (4, "right_elbow")):
            angle = shoulder if role.endswith("shoulder") else tilt-shoulder
            ticks, motor_angle, inside, travel = None, None, False, None
            if reference:
                entry = reference["servos"][str(pid)]
                if entry["role"] != role:
                    raise ValueError("姿态参考文件的关节映射不符")
                model_zero = entry["urdf_zero_ticks"]
                if not isinstance(model_zero, int) or not 0 <= model_zero <= 32767:
                    raise ValueError("姿态参考计数无效")
                ticks = model_zero + round(angle / DEG)
                motor_angle = model_zero * DEG + angle
                travel = entry.get("travel_ticks")
                if travel is None:
                    travel_known = False
                inside = 0 <= ticks <= 32767
            servos.append({"id": pid, "joint": role + "_joint", "angle_deg": angle,
                           "angle_rad": math.radians(angle), "servo_angle_deg": motor_angle,
                           "encoder_ticks": ticks, "inside_configured_command_range": inside,
                           "inside_recorded_travel": (None if travel is None else
                                                      travel["min"] <= ticks <= travel["max"]),
                           "travel_ticks": travel})
        ready = (reference is not None
                 and all(servo["inside_configured_command_range"] for servo in servos))
        if tilt:
            ready = ready and travel_known and all(s["inside_recorded_travel"] for s in servos)
        points = self.forward(shoulder, tilt-shoulder)
        qs = round(shoulder / DEG) * DEG
        qe = round((tilt-shoulder) / DEG) * DEG
        return {**self.parallel_faces(points, tilt), "tilt_deg": tilt,
                "reference_gap_mm": self.gap(shoulder, tilt-shoulder, 0),
                "requested_width_mm": width, "computed_width_mm": aperture(shoulder),
                "width_basis": "reference" if reference_width else "pad_gap",
                "quantized_width_mm": aperture(qs, qs+qe),
                "contact_offset_mm": contact_offset, "mode": "pinch" if tilt else "parallel",
                "servos": servos, "points_mm": points,
                "hardware_targets_ready": ready,
                "outside_recorded_travel_ids": [s["id"] for s in servos
                                                 if s["inside_recorded_travel"] is False],
                "travel_limits_known": travel_known,
                "zero_reference_available": reference is not None,
                "assumptions": ["内倾模式按已记录行程检查目标，未检查整机碰撞"] if tilt else ["平行指末节保持 URDF 零姿态朝向", "需核对重新设置的硬件零位及对应实物姿态",
                                "ready 只检查参考和编码器范围，未按已记录行程拦截。指面净距是目标姿态预测"]}

    def solve(self, width, ratio=1., contact_offset=0., tolerance=1.):
        if not all(math.isfinite(n) for n in (width, ratio, contact_offset, tolerance)):
            raise ValueError("请输入有限数值")
        if width < 0 or ratio < 0 or contact_offset < 0 or not 0 <= tolerance <= 2:
            raise ValueError("距离、比例、接触点补偿需为非负数，校准容差需在 0–2°")
        profile = load(self.config)
        records = {s.get("role"): (int(pid), s) for pid, s in profile["servos"].items()}
        lower, upper = 0., 180.
        for side in ("left", "right"):
            for joint, factor in (("shoulder", 1.), ("elbow", ratio)):
                role = f"{side}_{joint}"
                if role not in records:
                    raise ValueError(f"缺少 {role} 的映射")
                _, servo = records[role]
                if "sign" not in servo or "range_deg" not in servo:
                    raise ValueError(f"请先完成 {role} 的方向和端点校准")
                low, high = servo["range_deg"]
                if factor == 0:
                    if not low - tolerance <= 0 <= high + tolerance:
                        raise ValueError(f"{role} 的校准范围没有包含零位")
                else:
                    lower = max(lower, (low - tolerance) / factor)
                    upper = min(upper, (high + tolerance) / factor)
        if lower >= upper:
            raise ValueError("此肩肘比例下，四轴实测行程没有共同区间")
        # Use the first closing branch. Further rotation can bring the fingers past
        # each other and widen the mathematical gap again.
        samples = [(lower + (upper - lower) * i / 1000) for i in range(1001)]
        gaps = [self.gap(q, ratio * q, contact_offset) for q in samples]
        minimum = min(range(len(gaps)), key=gaps.__getitem__)
        samples, gaps = samples[:minimum + 1], gaps[:minimum + 1]
        feasible = [max(0., gaps[-1]), max(0., gaps[0])]
        if len(samples) < 2 or width < feasible[0] - 1e-6 or width > feasible[1] + 1e-6:
            raise ValueError(f"此姿态比例可求解的指尖点间距约为 {feasible[0]:.2f}–{feasible[1]:.2f} mm")
        for i in range(1, len(samples)):
            if gaps[i] <= width + 1e-9 <= gaps[i - 1] + 1e-9:
                low, high = samples[i - 1], samples[i]
                break
        else:
            raise ValueError("此间距没有对应的内收姿态")
        for _ in range(50):
            middle = (low + high) / 2
            if self.gap(middle, ratio * middle, contact_offset) > width:
                low = middle
            else:
                high = middle
        shoulder, elbow = (low + high) / 2, ratio * (low + high) / 2
        servos = []
        for side in ("left", "right"):
            for joint, angle in (("shoulder", shoulder), ("elbow", elbow)):
                role = f"{side}_{joint}"
                pid, servo = records[role]
                ticks = servo["zero_ticks"] + servo["sign"] * round(angle / DEG)
                hw_low, hw_high = servo["identity"]["range"]
                servos.append({"id": pid, "joint": role + "_joint",
                               "angle_deg": angle, "angle_rad": math.radians(angle),
                               "encoder_ticks": ticks,
                               "inside_configured_command_range": hw_low <= ticks <= hw_high})
        quantized_shoulder = round(shoulder / DEG) * DEG
        quantized_elbow = round(elbow / DEG) * DEG
        return {"requested_width_mm": width, "computed_width_mm": self.gap(shoulder, elbow, contact_offset),
                "quantized_width_mm": self.gap(quantized_shoulder, quantized_elbow, contact_offset),
                "elbow_ratio": ratio, "contact_offset_mm": contact_offset,
                "calibration_tolerance_deg": tolerance, "feasible_width_mm": feasible,
                "servos": sorted(servos, key=lambda s: s["id"]),
                "points_mm": self.forward(shoulder, elbow),
                "assumptions": ["软件零姿态与 URDF 零姿态重合", "夹持距离按指尖坐标点的 X 向间距定义",
                                "肩肘等比例内收，默认比例为 1", "姿态预览尚未做整机碰撞检查"],
                "hardware_targets_ready": all(abs(s["encoder_ticks"]) <= 32767 for s in servos)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().with_name("calibration.json"))
    parser.add_argument("--width", type=float, default=40., help="平行模式为指面净距，其他模式为参考点间距，mm")
    parser.add_argument("--reference-width", action="store_true", help="命令行平行模式沿用旧参考点间距")
    parser.add_argument("--elbow-ratio", type=float, default=1.)
    parser.add_argument("--contact-offset-mm", type=float, default=0.)
    parser.add_argument("--calibration-tolerance-deg", type=float, default=1.)
    parser.add_argument("--serve", action="store_true")
    parser.add_argument("--http-port", type=int, default=8767)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--speed", type=float, default=5.)
    parser.add_argument("--execute", action="store_true", help="把夹持距离下发到实机")
    parser.add_argument("--native-speed", action="store_true",
                        help="直接下发目标，使用舵机 41 号块里的速度和转矩")
    parser.add_argument("--torque", type=int, default=None,
                        help="运动转矩限制 1–1000（1000 = 100%%）；默认满速 1000、慢速 200")
    parser.add_argument("--servo-speed", type=int, default=3400,
                        help="满速模式的舵机速度值（默认 3400）")
    parser.add_argument("--tilt", type=float, help="单侧内倾增量 0–25°，按指面净距求解")
    parser.add_argument("--parallel", action="store_true", help="肩肘反向补偿，保持末节方向")
    parser.add_argument("--reference", type=Path, help="机械零点到 URDF 零姿态的四轴参考文件")
    args = parser.parse_args()
    if args.tilt is not None and (args.serve or args.parallel or args.reference_width or args.reference):
        parser.error("--tilt 单独用于命令行，使用默认姿态参考，不能与平行模式混用")
    use_pads = args.parallel or args.tilt is not None
    if args.reference_width and (not args.parallel or args.serve):
        parser.error("--reference-width 仅用于命令行 --parallel")
    model = Kinematics(args.urdf, args.config, args.reference)
    controller = Controller(args.config, args.port, args.baud)
    if not args.serve:
        if use_pads:
            result = model.parallel(args.width, args.contact_offset_mm,
                                    reference_width=args.reference_width, tilt=args.tilt or 0.)
            if args.tilt is not None:
                result["hardware_targets_ready"] &= (result["travel_limits_known"]
                                                     and not result["outside_recorded_travel_ids"])
        else:
            result = model.solve(args.width, args.elbow_ratio, args.contact_offset_mm,
                                 args.calibration_tolerance_deg)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if result.get("outside_recorded_travel_ids"):
            import sys
            print(f"警告：目标超出记录行程，舵机 ID {result['outside_recorded_travel_ids']}。", file=sys.stderr)
        if args.execute:
            if args.tilt is not None and not result["hardware_targets_ready"]:
                raise ValueError("内倾目标超出记录行程或缺少标定，已阻止下发")
            if not result["hardware_targets_ready"]:
                raise ValueError("平行模式需要 joint_reference.json 中的 URDF 零姿态参考")
            torque = args.torque if args.torque is not None else (1000 if args.native_speed else 200)
            outcome = controller.move({s["id"]: s["encoder_ticks"] for s in result["servos"]}, args.speed,
                                      reference=use_pads, native=args.native_speed,
                                      torque=torque, servo_speed=args.servo_speed)
            positions = controller.status()["positions"]
            print(json.dumps({
                "motion_result": "stalled_or_timeout" if outcome == "contact" else "within_tolerance",
                "last_feedback_ticks": positions,
                "feedback_minus_target_ticks": {
                    s["id"]: positions[s["id"]] - s["encoder_ticks"] for s in result["servos"]
                },
            }, ensure_ascii=False))
        return
    token = secrets.token_urlsafe(24)
    page = Path(__file__).with_name("gripper_width.html").read_text().replace("__TOKEN__", token).encode()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == "/":
                self.reply(200, page, "text/html")
            elif url.path == "/status":
                self.reply(200, json.dumps(controller.status(), ensure_ascii=False).encode(), "application/json")
            elif url.path == "/solve":
                try:
                    query = parse_qs(url.query)
                    width = float(query.get("width", ["10"])[0])
                    offset = float(query.get("offset", ["0"])[0])
                    mode = query.get("mode", ["pinch"])[0]
                    if mode in ("parallel", "pinch"):
                        tilt = 0. if mode == "parallel" else float(query.get("tilt", ["10"])[0])
                        result = model.parallel(width, offset if mode == "parallel" else 0., tilt=tilt)
                    else:
                        result = model.solve(width, float(query.get("ratio", ["1"])[0]),
                                             offset, args.calibration_tolerance_deg)
                    self.reply(200, json.dumps(result, ensure_ascii=False).encode(), "application/json")
                except (OSError, ValueError, KeyError) as exc:
                    self.reply(400, json.dumps({"error": str(exc)}, ensure_ascii=False).encode(), "application/json")
            else:
                self.reply(404, b"", "text/plain")

        def reply(self, status, content, kind):
            self.send_response(status)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def do_POST(self):
            if self.headers.get("X-Control-Token") != token:
                self.reply(403, b"{}", "application/json")
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024:
                    raise ValueError("请求长度无效")
                data = json.loads(self.rfile.read(length))
                if self.path == "/move":
                    native = bool(data.get("native"))
                    torque = int(data.get("torque", 1000))
                    mode = data.get("mode", "pinch")
                    if mode in ("parallel", "pinch"):
                        if mode == "parallel":
                            result = model.parallel(float(data["width"]), float(data.get("offset", 0)))
                            if not result["hardware_targets_ready"]:
                                raise ValueError("平行模式需要 joint_reference.json 中的 URDF 零姿态参考")
                        else:
                            result = model.parallel(float(data["width"]), 0.,
                                                    tilt=float(data.get("tilt", 10)))
                            if not result["hardware_targets_ready"]:
                                raise ValueError("内倾目标超出记录行程或缺少姿态参考")
                        controller.start(result, args.speed, reference=True, native=native,
                                         torque=torque, servo_speed=args.servo_speed)
                    else:
                        result = model.solve(float(data["width"]), float(data["ratio"]),
                                             float(data["offset"]), args.calibration_tolerance_deg)
                        controller.start(result, args.speed, native=native,
                                         torque=torque, servo_speed=args.servo_speed)
                elif self.path == "/stop":
                    controller.stop()
                else:
                    raise ValueError("未知操作")
                self.reply(200, json.dumps(controller.status(), ensure_ascii=False).encode(), "application/json")
            except (BusError, OSError, ValueError, KeyError, TypeError) as exc:
                self.reply(400, json.dumps({"error": str(exc)}, ensure_ascii=False).encode(), "application/json")

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    url = f"http://127.0.0.1:{args.http_port}"
    print(f"夹持距离预览  {url}", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    def terminate(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if controller.worker and controller.worker.is_alive():
            controller.stop_event.set()
            controller.worker.join(timeout=5)
        try:
            controller.stop()
        finally:
            server.server_close()


if __name__ == "__main__":
    try:
        main()
    except (BusError, OSError, ValueError, KeyError) as exc:
        raise SystemExit(str(exc)) from None
