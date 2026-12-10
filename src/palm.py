"""Parametric palm for two copies of the supplied Fast-hand finger."""
from pathlib import Path
import build123d as bd
from cad import model, step
from gripper import plate
import palm_layout as g

SPAN=model.param("palm_shoulder_spacing",g.SPACING,min=70,max=105,unit="mm")
SEAT_DIA=model.param("horn_seat_diameter",18.0,min=16,max=20,unit="mm")
EAR_DIA=model.param("horn_ear_diameter",24.0,min=22,max=27,unit="mm")
VENDOR=Path(__file__).resolve().parent.parent/"vendor"/"快手2.STEP"

@model
def palm():
    shell=plate(g.bridge_profile(SPAN),g.WRIST_HOLES,g.BRIDGE_BOTTOM,g.BRIDGE_TOP-g.BRIDGE_BOTTOM)
    turn_down=bd.Rot(-90,0,0)
    for x in (-SPAN/2,SPAN/2):
        for level in (g.TOP,g.BOTTOM-g.PLATE):
            ear=plate(g.ear_profile(x),g.holes_at(g.CASE_HOLES,x),level,g.PLATE)
            shell=shell+turn_down*ear
    shell=shell+plate(g.WRIST_PROFILE,g.WRIST_HOLES,g.BRIDGE_TOP,g.WRIST_HEIGHT)
    shell.label="Palm_solid_bridge"
    shell.color="#667f94"
    assert shell.is_valid and len(shell.solids())==1
    return shell

def cylinder_at(x,y,z,r,height):
    return bd.Pos(x,y,z)*bd.Cylinder(r,height,align=(bd.Align.CENTER,bd.Align.CENTER,bd.Align.MIN))

def stock_yokes(finger):
    candidates=[p for p in finger.children if not p.children and
                30.99<p.bounding_box().size.Z<31.01 and p.bounding_box().size.Y>30]
    assert len(candidates)==2
    return sorted(candidates,key=lambda p:p.bounding_box().min.Y)

def enlarged_seat(yoke,shaft):
    b=yoke.bounding_box()
    x,y=shaft.X,shaft.Y
    z_min,z_max=b.min.Z,b.max.Z
    inner,outer=SEAT_DIA/2,EAR_DIA/2
    assert outer-inner>=1.5
    out=yoke
    for z,cut_z in ((z_min,z_min+1),(z_max-3,z_max-3.2)):
        ring=cylinder_at(x,y,z,outer,3)-cylinder_at(x,y,z-0.1,inner,3.2)
        out=out+ring
        out=out-cylinder_at(x,y,cut_z,inner,2.2)
    assert out.is_valid and len(out.solids())==1
    out.color="#93aabf"
    return out

def updated_links(imported):
    proximal,distal=stock_yokes(imported)
    servos=sorted([p for p in imported.children if p.children],key=lambda p:p.bounding_box().min.Y)
    assert len(servos)==2
    a=enlarged_seat(proximal,servos[0].location.position)
    b=enlarged_seat(distal,servos[1].location.position)
    a.label,b.label="Proximal_yoke_18mm","Distal_yoke_18mm"
    return a,b

def at_print_origin(shape):
    box=shape.bounding_box()
    return bd.Pos(-box.center().X,-box.center().Y,-box.min.Z)*shape

@model
def proximal_print_part():
    return at_print_origin(updated_links(step.read(VENDOR))[0])

@model
def distal_print_part():
    return at_print_origin(updated_links(step.read(VENDOR))[1])

@model
def palm_with_fingers():
    imported=step.read(VENDOR)
    # The root servo is the case occurrence at the smaller Y coordinate.
    root=min(imported.children,key=lambda child:child.bounding_box().min.Y)
    assert abs(root.location.position.Y+47.0798074)<0.02, (
        root.label, root.location, [child.label for child in imported.children]
    )
    # Flip the selected fingertip about its long axis, through the center
    # of the mounting bore and midway between its two cheek seats.
    original=list(imported.children)
    old_prox,old_dist=stock_yokes(imported)
    new_prox,new_dist=updated_links(imported)
    source_parts=[new_prox if part.label==old_prox.label else
                  new_dist if part.label==old_dist.label else part for part in original]
    tip=max(source_parts,key=lambda child:child.bounding_box().max.Y)
    tip_bounds=tip.bounding_box()
    assert len(tip.solids())==1 and 24.9<tip_bounds.size.Y<25.1
    center=tip_bounds.center()
    at_center=bd.Pos(center.X,center.Y,center.Z)
    flipped_tip=at_center*bd.Rot(0,180,0)*at_center.inverse()*tip
    flipped_tip.label="Right_fingertip_turned"
    normalize=bd.Rot(-90,0,0)*root.location.inverse()
    left_position=bd.Pos(-SPAN/2,0,0)*normalize
    left=bd.Compound(children=[left_position*part for part in source_parts],
                     label="Left_reference_finger")
    right_position=bd.Pos(SPAN/2,0,0)*normalize
    right_parts=[right_position*(flipped_tip if child is tip else child)
                 for child in source_parts]
    right=bd.Compound(children=right_parts,label="Right_reference_finger")
    return bd.Compound(children=[palm().shape,left,right],label="Two_finger_palm_fit_check")

if __name__=="__main__":
    palm()
    palm_with_fingers()
    proximal_print_part()
    distal_print_part()
