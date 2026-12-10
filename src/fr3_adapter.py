"""Mechanical adapter from Franka FR3 ISO 9409-1-A50 to the V0.4 gripper."""
from pathlib import Path
import build123d as bd
from cad import model, step
import fr3_layout as g

T = model.param("adapter_thickness", g.THICKNESS, min=11.0, max=18.0, unit="mm")
OD = model.param("adapter_diameter", g.PLATE_OD, min=67.0, max=76.0, unit="mm")
ROOT = Path(__file__).resolve().parent.parent

def cylinder(x, y, z, diameter, height):
    return bd.Pos(x,y,z)*bd.Cylinder(diameter/2,height,
        align=(bd.Align.CENTER,bd.Align.CENTER,bd.Align.MIN))

@model
def fr3_adapter():
    adapter=cylinder(0,0,0,OD,T)
    for x,y in g.ROBOT_HOLES:
        adapter=adapter-cylinder(x,y,-0.1,g.ROBOT_CLEARANCE,T+0.2)
        adapter=adapter-cylinder(x,y,-0.1,g.COUNTERBORE,g.COUNTERBORE_DEPTH+0.1)
    for x,y in g.PALM_HOLES:
        adapter=adapter-cylinder(x,y,-0.1,g.PALM_TAP_DRILL,g.PALM_DRILL_DEPTH+0.1)
    adapter=adapter-cylinder(*g.DOWEL,T-g.DOWEL_DEPTH,g.DOWEL_DIA,g.DOWEL_DEPTH+0.1)
    adapter=adapter-cylinder(0,0,-0.1,g.WIRE_DIA,T+0.2)
    adapter.label="FR3_adapter_70"
    adapter.color="#4e96a5"
    assert adapter.is_valid and len(adapter.solids())==1
    return adapter

def robot_interface():
    """Only the envelope and mating features visible in figure 5.14."""
    face=cylinder(0,0,0,63,9)+cylinder(0,0,9,88,6)
    face=face-cylinder(0,0,-0.1,31.5,15.2)
    for x,y in g.ROBOT_HOLES:
        face=face-cylinder(x,y,-0.1,6,8.6)
    face=face-cylinder(*g.DOWEL,-0.1,6,8.1)
    face.label="FR3_interface_reference_only"
    face.color="#b9c5ce"
    return face

@model
def fr3_gripper_fit():
    grip=step.read(ROOT/"STEP"/"v04"/"FastHand_Palm_Fit_V04.step")
    grip.label="FastHand_V04"
    at_palm=bd.Pos(*g.PALM_XYZ)
    adapter=at_palm*fr3_adapter().shape
    adapter.label="FR3_adapter"
    robot=at_palm*bd.Pos(0,0,T)*robot_interface()
    return bd.Compound(children=[grip,adapter,robot],label="FR3_gripper_fit")

if __name__=="__main__":
    fr3_adapter()
    fr3_gripper_fit()
