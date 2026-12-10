"""Export the verified ID63.3/short10 CAD assembly as an SI URDF package."""

from math import hypot, pi, radians
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

sys.path.insert(0, str(Path(sys.executable).resolve().parent.parent / "lib"))

import FreeCAD as App
import MeshPart
import Part
from FreeCAD import Vector as V


PACKAGE = "fasthand_fr3_description"
MATE_CENTER = V(0, -8, 40)
TO_MOUNT = App.Placement(MATE_CENTER, App.Rotation(V(1, 0, 0), 180)).inverse()
CAMERA_BACK = (0.0, 46.0, 24.0)  # millimetres in the mounting frame
CAMERA_RPY = (0, -pi / 2, pi / 2)
OPTICAL_RPY = (-pi / 2, 0, -pi / 2)
GRIP_TCP = (0, 0, 119.0)
DENSITY_KG_PER_MM3 = 1.25e-6  # uniform solid approximation for printed components
SERVO_MASS_KG = 0.021  # nominal per HD-1910-C001
CAMERA_MASS_KG = 0.068
ANGLE_MIN, ANGLE_MAX = radians(-10), radians(14)
EFFORT_NM, VELOCITY_RAD_S = 0.25, 4.0  # conservative initial simulation settings


def to_mount(point):
    return TO_MOUNT.multVec(point)


def vector_text(vector, scale=1):
    return " ".join(f"{0 if abs(number * scale) < 1e-12 else number * scale:.10g}" for number in vector)


def seat_axis(part):
    centers = []
    for face in part.Faces:
        cylinder = face.Surface
        if isinstance(cylinder, Part.Cylinder) and abs(cylinder.Radius - 9) < 1e-5:
            assert abs(cylinder.Axis.y) > .99999
            centers.append(cylinder.Center)
    x, z = centers[0].x, centers[0].z
    assert len(centers) >= 2
    assert all(hypot(p.x-x, p.z-z) < 1e-6 for p in centers)
    return V(x, MATE_CENTER.y, z)


def split_servo(parts, pivot):
    # HD-1910 horn/disc, output assembly and the two coaxial screws.
    fixed, moving, cases = [], [], []
    volumes = {index: shape.Volume for index, shape in enumerate(parts)}
    total = sum(volumes.values())
    for index, shape in enumerate(parts):
        b = shape.BoundBox
        centered = max(abs(b.XMin-pivot.x), abs(b.XMax-pivot.x),
                       abs(b.ZMin-pivot.z), abs(b.ZMax-pivot.z)) < 8.85
        outside_case = b.YMax > 4 or (b.YMin < -21 and b.YMax < -16)
        piece = (shape, SERVO_MASS_KG * volumes[index] / total)
        if centered and outside_case:
            moving.append(piece)
        else:
            fixed.append(piece)
            if volumes[index] > 500:
                cases.append(shape)
    assert len(fixed) == 9 and len(moving) == 5 and len(cases) == 3, (
        len(fixed), len(moving), len(cases))
    return fixed, moving, cases


def printed(*parts):
    return [(part, part.Volume * DENSITY_KG_PER_MM3) for part in parts]


def origin(parent, xyz, rpy=(0, 0, 0)):
    return ET.SubElement(parent, "origin", xyz=vector_text(xyz, .001), rpy=vector_text(rpy))


def add_joint(robot, name, parent_name, child_name, xyz, rpy=(0, 0, 0), axis=None):
    joint = ET.SubElement(robot, "joint", name=name, type="revolute" if axis is not None else "fixed")
    origin(joint, xyz, rpy)
    ET.SubElement(joint, "parent", link=parent_name)
    ET.SubElement(joint, "child", link=child_name)
    if axis is not None:
        ET.SubElement(joint, "axis", xyz=vector_text(axis))
        ET.SubElement(joint, "limit", lower=f"{ANGLE_MIN:.12g}", upper=f"{ANGLE_MAX:.12g}",
                      effort=str(EFFORT_NM), velocity=str(VELOCITY_RAD_S))


def add_inertia(link, pieces):
    total = sum(mass for _, mass in pieces)
    centroid = sum((shape.CenterOfMass * mass for shape, mass in pieces), V()) / total
    tensor = [[0.0 for _ in range(3)] for _ in range(3)]
    for shape, mass in pieces:
        matrix = shape.MatrixOfInertia
        distance = tuple(shape.CenterOfMass - centroid)
        distance2 = sum(number**2 for number in distance)
        for row in range(3):
            for col in range(3):
                central = getattr(matrix, f"A{row+1}{col+1}") * mass / shape.Volume
                translated = mass * ((distance2 if row == col else 0) - distance[row]*distance[col])
                tensor[row][col] += 1e-6 * (central + translated)
    element = ET.SubElement(link, "inertial")
    origin(element, centroid)
    ET.SubElement(element, "mass", value=f"{total:.10g}")
    axes = ("x", "y", "z")
    ET.SubElement(element, "inertia", {
        f"i{axes[row]}{axes[col]}": f"{tensor[row][col]:.10g}"
        for row in range(3) for col in range(row, 3)
    })


def transform_to_link(shape, local):
    result = shape.copy()
    result.Placement = local * result.Placement
    return result


def mesh_for(link, name, kind, parts, destination, colour=None):
    shape = Part.makeCompound(parts)
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.075,
                                  AngularDeflection=0.19, Relative=False)
    assert mesh.CountFacets > 10
    filename = f"{name}_{kind}.stl"
    mesh.write(str(destination / "meshes" / filename))
    item = ET.SubElement(link, kind, name=f"{name}_{kind}")
    geometry = ET.SubElement(item, "geometry")
    ET.SubElement(geometry, "mesh", filename=f"package://{PACKAGE}/meshes/{filename}", scale="0.001 0.001 0.001")
    if colour:
        ET.SubElement(item, "material", name=colour)


def add_link(robot, name, base_position, rotation, pieces, collision, destination, colour):
    frame = App.Placement(V(*base_position), rotation)
    local = frame.inverse() * TO_MOUNT
    placed_masses = [(transform_to_link(shape, local), mass) for shape, mass in pieces]
    link = ET.SubElement(robot, "link", name=name)
    add_inertia(link, placed_masses)
    mesh_for(link, name, "visual", [part for part, _ in placed_masses], destination, colour)
    mesh_for(link, name, "collision", [transform_to_link(shape, local) for shape in collision], destination)


def generate(assembly, destination):
    parts = Part.read(str(assembly)).Solids
    assert len(parts) == 67, len(parts)
    robot = ET.Element("robot", name="fasthand_fr3_id63p3_short10")
    robot.append(ET.Comment(
        " Source CAD: FastHand_FR3_Gemini305_Short10_ID63p3_Fit.step. "
        "URDF uses SI; mesh vertices are in mm and scaled by 0.001. "
        "Joint zero is the STEP pose; positive is inwards. Limits, effort, "
        "velocity, inertials and camera extrinsics are initial model values. "
    ))
    for name, rgba in (
        ("palm_blue", "0.30 0.51 0.58 1"), ("finger_blue", "0.54 0.65 0.75 1"),
        ("finger_light", "0.72 0.78 0.83 1"), ("camera_charcoal", "0.19 0.22 0.25 1"),
    ):
        material = ET.SubElement(robot, "material", name=name)
        ET.SubElement(material, "color", rgba=rgba)

    palm, = [shape for shape in parts if shape.BoundBox.XLength > 105]
    bracket, = [shape for shape in parts if abs(shape.Volume-4115.986) < .01]
    camera = [shape for shape in parts if shape.BoundBox.XMin > -22 and shape.BoundBox.XMax < 22
              and shape.BoundBox.YMax < -32 and shape.BoundBox.ZMax < 18]
    assert len(camera) == 3
    camera_housing = max(camera, key=lambda shape: shape.Volume)
    camera_volume = sum(shape.Volume for shape in camera)
    fingers = {}
    fixed_pieces = printed(palm, bracket)
    fixed_collision = [palm, bracket]
    for hand, side in (("left", -1), ("right", 1)):
        finger = [shape for shape in parts
                  if min(side*shape.BoundBox.XMin, side*shape.BoundBox.XMax) > 25]
        assert len(finger) == 31
        proximal, = [shape for shape in finger if shape.BoundBox.ZLength > 44]
        distal, = [shape for shape in finger if shape.BoundBox.ZLength > 36 and shape.BoundBox.ZMax < -20]
        tip, = [shape for shape in finger if shape.BoundBox.ZMin < -88]
        shoulder_axis, elbow_axis = seat_axis(proximal), seat_axis(distal)
        assert abs((elbow_axis-shoulder_axis).Length - 47.5) < 1e-5
        servos = [shape for shape in finger if shape not in (proximal, distal, tip)]
        shoulder_servo = [shape for shape in servos if shape.BoundBox.Center.z > -20]
        elbow_servo = [shape for shape in servos if shape.BoundBox.Center.z < -20]
        shoulder_case, shoulder_horn, shoulder_collision = split_servo(shoulder_servo, shoulder_axis)
        elbow_case, elbow_horn, elbow_collision = split_servo(elbow_servo, elbow_axis)
        fixed_pieces.extend(shoulder_case)
        fixed_collision.extend(shoulder_collision)
        fingers[hand] = (side, to_mount(shoulder_axis), to_mount(elbow_axis),
                         [*printed(proximal), *shoulder_horn, *elbow_case], [proximal, *elbow_collision],
                         [*printed(distal, tip), *elbow_horn], [distal, tip], tip)

    ET.SubElement(robot, "link", name="fr3_gripper_mount")
    add_link(robot, "gripper_base_link", (0, 0, 0), App.Rotation(), fixed_pieces,
             fixed_collision, destination, "palm_blue")
    add_joint(robot, "gripper_base_fixed", "fr3_gripper_mount", "gripper_base_link", (0, 0, 0))
    for hand, (side, shoulder, elbow, upper, upper_collision, lower, lower_collision, tip) in fingers.items():
        proximal_name, distal_name = f"{hand}_proximal_link", f"{hand}_distal_link"
        add_link(robot, proximal_name, shoulder, App.Rotation(), upper, upper_collision, destination, "finger_blue")
        add_link(robot, distal_name, elbow, App.Rotation(), lower, lower_collision, destination, "finger_light")
        add_joint(robot, f"{hand}_shoulder_joint", "gripper_base_link", proximal_name, shoulder, axis=(0, -side, 0))
        add_joint(robot, f"{hand}_elbow_joint", proximal_name, distal_name, elbow-shoulder, axis=(0, -side, 0))
        tip_box = tip.BoundBox
        tip_reference = to_mount(V(tip_box.Center.x, MATE_CENTER.y, tip_box.ZMin))
        tip_frame = f"{hand}_fingertip"
        ET.SubElement(robot, "link", name=tip_frame)
        add_joint(robot, f"{tip_frame}_fixed", distal_name, tip_frame, tip_reference-elbow)

    camera_rotation = App.Rotation(90, -90, 0)
    camera_parts = [(shape, CAMERA_MASS_KG * shape.Volume / camera_volume) for shape in camera]
    add_link(robot, "gemini305_link", CAMERA_BACK, camera_rotation, camera_parts, [camera_housing],
             destination, "camera_charcoal")
    add_joint(robot, "gemini305_mount_fixed", "gripper_base_link", "gemini305_link", CAMERA_BACK, CAMERA_RPY)
    optical_frame = "gemini305_optical_frame"
    ET.SubElement(robot, "link", name=optical_frame)
    add_joint(robot, "gemini305_optical_fixed", "gemini305_link", optical_frame, (23.03, 0, 0), OPTICAL_RPY)
    ET.SubElement(robot, "link", name="gripper_tcp")
    add_joint(robot, "gripper_tcp_fixed", "gripper_base_link", "gripper_tcp", GRIP_TCP)

    ET.indent(robot, space="  ")
    output = destination / "urdf" / "fasthand_fr3.urdf"
    ET.ElementTree(robot).write(output, encoding="utf-8", xml_declaration=True)
    print(output)


if __name__ == "__main__":
    generate(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
