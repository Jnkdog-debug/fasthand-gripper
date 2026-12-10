"""Reinforced one-piece FR3 direct-mount palm for the FastHand V0.4 fingers."""
from pathlib import Path
import build123d as bd
from cad import model, step
from fr3_adapter import robot_interface, cylinder
from gripper import plate
import palm_layout as palm
import fr3_collar_layout as g

SPAN=model.param("collar_palm_shoulder_spacing",palm.SPACING,min=76,max=105,unit="mm")
ROOT=Path(__file__).resolve().parent.parent

def round_transitions(solid):
    edges=[]
    for edge in solid.edges():
        box=edge.bounding_box()
        if box.size.Z<0.1 or abs(box.size.X)+abs(box.size.Y)>1e-5:
            continue
        p=edge.center()
        if any(abs(p.X-x)+abs(p.Y-y)<1e-5 for x,y in g.TRANSITION_VERTICES):
            edges.append(edge)
    assert len(edges)==4
    return bd.fillet(edges,g.FILLET)

@model
def fr3_collar_palm():
    through=g.on_palm(g.ROBOT_HOLES,g.ROBOT_CLEARANCE)+[(0,g.CENTER_Y,g.WIRE_DIA/2)]
    body=plate(g.bridge_outline(SPAN),through,g.BRIDGE_BOTTOM,g.SEAT_Z-g.BRIDGE_BOTTOM)
    body=round_transitions(body)
    down=bd.Rot(-90,0,0)
    for x in (-SPAN/2,SPAN/2):
        for level in (palm.TOP,palm.BOTTOM-palm.PLATE):
            ear=plate(palm.ear_profile(x),palm.holes_at(palm.CASE_HOLES,x),level,palm.PLATE)
            body=body+down*ear
    for x,y,r in g.on_palm(g.ROBOT_HOLES,g.COUNTERBORE):
        tool=bd.Pos(x,y,g.BRIDGE_BOTTOM+(g.COUNTERBORE_DEPTH-0.1)/2)*bd.Cylinder(r,g.COUNTERBORE_DEPTH+0.1)
        body=body-tool
    for x,y,r in g.on_palm([g.DOWEL],g.DOWEL_DIA):
        tool=bd.Pos(x,y,g.SEAT_Z+(0.1-g.DOWEL_DEPTH)/2)*bd.Cylinder(r,g.DOWEL_DEPTH+0.1)
        body=body-tool
    ring=cylinder(0,g.CENTER_Y,g.SEAT_Z,g.COLLAR_OD,g.COLLAR_HEIGHT)
    ring=ring-cylinder(0,g.CENTER_Y,g.SEAT_Z-.1,g.COLLAR_ID,g.COLLAR_HEIGHT+.2)
    body=body+ring
    body.label="FR3_collar_palm"
    body.color="#4e8498"
    assert body.is_valid and len(body.solids())==1
    return body

@model
def fr3_collar_fit():
    stock=step.read(ROOT/"STEP"/"v04"/"FastHand_Palm_Fit_V04.step")
    fingers=[p for p in stock.children if p.bounding_box().min.Z < -90]
    assert len(fingers)==2
    fingers.sort(key=lambda p:p.bounding_box().center().X)
    offset=(SPAN-palm.SPACING)/2
    fingers=[bd.Pos(s*offset,0,0)*p for s,p in zip((-1,1),fingers)]
    robot=bd.Pos(0,g.CENTER_Y,g.SEAT_Z)*robot_interface()
    return bd.Compound(children=[fr3_collar_palm().shape,*fingers,robot],label="FR3_collar_gripper_fit")

if __name__=="__main__":
    fr3_collar_palm()
    fr3_collar_fit()
