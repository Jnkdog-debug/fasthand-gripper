"""HD-1910 two-finger gripper. Run: cad run src/gripper.py."""
from pathlib import Path
import build123d as bd
from cad import model, step
from cad.build123d import configuration_sequence, mechanism_state
import layout as g

SPAN = model.param("shoulder_spacing", 86.0, min=80, max=105, unit="mm")
UPPER = model.param("proximal_length", 57.0, min=52, max=70, unit="mm")
LOWER = model.param("distal_length", 48.0, min=44, max=60, unit="mm")
PAD = model.param("pad_thickness", 3.0, min=2, max=5, unit="mm")
SERVO_STEP = Path(__file__).resolve().parent.parent / "vendor" / "HD-1910-C001-20260902.stp"

def plate(points, holes, z, thickness):
    with bd.BuildSketch() as sketch:
        bd.Polygon(*points, align=None)
        for x, y, radius in holes:
            with bd.Locations((x,y)):
                bd.Circle(radius, mode=bd.Mode.SUBTRACT)
    return bd.Pos(0,0,z) * bd.extrude(sketch.sketch, amount=thickness)

def part(shape, name, color):
    shape.label, shape.color = name, color
    return shape

def fixed(parent, child, label, origin):
    frame = bd.Location(origin)
    a = bd.RigidJoint(label, parent, frame)
    b = bd.RigidJoint(label, child, frame)
    a.connect_to(b)

def pivot(parent, child, label, origin, hand, ranges):
    hinge = bd.RevoluteJoint(label, parent, axis=bd.Axis(origin, (0,0,-hand)), angular_range=ranges)
    hinge.connect_to(bd.RigidJoint(label, child, hinge.location), angle=0)

@model
def gripper():
    base = part(plate(g.base_outline(SPAN), g.base_holes(SPAN), g.CASE_FACE, g.CARRIER_T),
                "Palm_crossbar", "#33485e")
    vendor = step.read(SERVO_STEP).children[0]
    case_parts, rotor_parts = [], []
    for piece in vendor.children:
        b = piece.bounding_box()
        rot = g.rotor_component((b.min.X,b.max.X,b.min.Y,b.max.Y,b.min.Z,b.max.Z))
        (rotor_parts if rot else case_parts).append(piece)
    assert len(rotor_parts) == 5 and len(case_parts) == 9
    servo = bd.Compound(children=case_parts, label="Servo_case")
    rotor = bd.Compound(children=rotor_parts, label="Servo_rotor")
    added = [base]
    for side, hand in (("L", 1), ("R", -1)):
        x = -hand * SPAN / 2
        root = bd.Pos(x,0,0)
        elbow = bd.Pos(x,UPPER,g.ELBOW_LEVEL)
        arm = part(root * plate(g.proximal_outline(UPPER), g.proximal_holes(UPPER), g.HORN_FACE, g.CARRIER_T),
                   f"{side}_Proximal", "#577488")
        rear = part(root * plate(g.proximal_rear_outline(), g.HORN_HOLES+g.SPACER_HOLES,
                                   g.IDLER_FACE-g.CHEEK_T,g.CHEEK_T),
                    f"{side}_Proximal_rear", "#577488")
        spacers = []
        for i, (sx,sy,r) in enumerate(g.SPACER_HOLES, 1):
            ring = bd.Cylinder(g.SPACER_RADIUS, g.HORN_FACE-g.IDLER_FACE) - bd.Cylinder(r, g.HORN_FACE-g.IDLER_FACE)
            located = root * bd.Pos(sx,sy,(g.HORN_FACE+g.IDLER_FACE)/2) * ring
            spacers.append(part(located,f"{side}_Cross_spacer_{i}","#8296a8"))
        ear = g.distal_ear_outline()
        ear_front = plate(ear, g.HORN_HOLES, g.HORN_FACE, g.FINGER_T)
        ear_rear = plate(ear, g.HORN_HOLES, g.IDLER_FACE-g.CHEEK_T, g.CHEEK_T)
        bridge = plate(g.distal_bridge_outline(), [], g.IDLER_FACE, g.HORN_FACE-g.IDLER_FACE)
        u_local = ear_front + bridge + ear_rear
        tip_local = plate(g.tip_outline(LOWER,hand), [], g.IDLER_FACE, g.HORN_FACE-g.IDLER_FACE)
        for fx, fz in g.TIP_MOUNT:
            u_bore = bd.Pos(fx,(g.U_BRIDGE_START+g.U_BRIDGE_END)/2,fz) * bd.Rot(90,0,0) * bd.Cylinder(1.3,5)
            tip_bore = bd.Pos(fx,g.U_BRIDGE_END+3.25,fz) * bd.Rot(90,0,0) * bd.Cylinder(1.05,7.5)
            u_local = u_local - u_bore
            tip_local = tip_local - tip_bore
        yoke = part(elbow * u_local, f"{side}_Distal_U_yoke", "#7e9ab0")
        finger = part(elbow * tip_local, f"{side}_Finger_tip", "#9db6c7")
        pad = part(elbow * plate(g.pad_outline(LOWER,hand,PAD), [], g.IDLER_FACE, g.HORN_FACE-g.IDLER_FACE),
                   f"{side}_Pad", "#0b9188")
        root_servo = root * servo
        root_servo.label = f"{side}_Shoulder_servo"
        distal_servo = elbow * servo
        distal_servo.label = f"{side}_Elbow_servo"
        root_rotor = root * rotor
        root_rotor.label = f"{side}_Shoulder_rotor"
        distal_rotor = elbow * rotor
        distal_rotor.label = f"{side}_Elbow_rotor"
        fixed(arm, root_rotor, f"{side}_shoulder_horns", (x,0,g.HORN_FACE))
        fixed(yoke, distal_rotor, f"{side}_elbow_horns", (x,UPPER,g.HORN_FACE+g.ELBOW_LEVEL))
        fixed(arm, rear, f"{side}_rear_plate", (x,0,g.IDLER_FACE))
        for i, spacer in enumerate(spacers, 1):
            fixed(arm, spacer, f"{side}_spacer_{i}", (x,g.SPACER_Y,0))
        fixed(base, root_servo, f"{side}_shoulder_case", (x,0,g.CASE_FACE))
        fixed(arm, distal_servo, f"{side}_elbow_case", (x,UPPER,g.HORN_FACE))
        fixed(yoke, finger, f"{side}_tip_mount", (x,UPPER+g.U_BRIDGE_END,g.ELBOW_LEVEL))
        fixed(finger, pad, f"{side}_pad_mount", (x,UPPER+LOWER-10,g.ELBOW_LEVEL))
        pivot(base, arm, f"{side}_shoulder", (x,0,g.HORN_FACE), hand, g.BASE_ANGLES)
        pivot(arm, yoke, f"{side}_elbow", (x,UPPER,g.HORN_FACE+g.ELBOW_LEVEL), hand, g.ELBOW_ANGLES)
        added.extend((root_servo,root_rotor,arm,rear,*spacers,distal_servo,distal_rotor,yoke,finger,pad))
    assembly = bd.Compound(children=added, label="HD1910_Gripper_V0_2")
    for name, (a,b) in g.POSES.items():
        mechanism_state(assembly,name,L_shoulder=a,R_shoulder=a,L_elbow=b,R_elbow=b)
    return configuration_sequence(assembly,"grip_cycle",[(0,"wide"),(1,"nominal"),(2,"pinch"),(3,"wide")])

if __name__ == "__main__":
    gripper()
