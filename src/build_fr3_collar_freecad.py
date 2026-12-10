"""Generate the editable FR3 direct-mount palm in FreeCAD."""
from pathlib import Path
import sys
from build_freecad import App, Part, Sketcher, V, add_pad, constrain_point
import fr3_collar_layout as g
import palm_layout as palm

def cut(body,label,holes,level,depth,from_bottom):
    profile=body.newObject("Sketcher::SketchObject","Profile")
    profile.Label=label+" profile"
    sign=-1 if from_bottom else 1
    profile.Placement=App.Placement(V(0,0,level),App.Rotation(V(1,0,0),180 if from_bottom else 0))
    for x,y,r in holes:
        center=(x,sign*y)
        index=profile.addGeometry(Part.Circle(V(*center,0),V(0,0,1),r),False)
        constrain_point(profile,index,3,center,center,None)
        profile.addConstraint(Sketcher.Constraint("Radius",index,r))
    pocket=body.newObject("PartDesign::Pocket","Pocket")
    pocket.Label,pocket.Profile,pocket.Length=label,profile,depth
    body.Document.recompute()
    assert pocket.Shape.isValid() and len(pocket.Shape.Solids)==1
    return pocket

def round_transitions(body,bridge):
    selected=[]
    for i,e in enumerate(bridge.Shape.Edges,1):
        b=e.BoundBox
        if b.ZLength<0.1 or (abs(b.XLength)+abs(b.YLength))>1e-5:
            continue
        p=b.Center
        if any(abs(p.x-x)+abs(p.y-y)<1e-5 for x,y in g.TRANSITION_VERTICES):
            selected.append(f"Edge{i}")
    assert len(selected)==4,selected
    rounder=body.newObject("PartDesign::Fillet","ShoulderFillets")
    rounder.Label="Four R2 bridge transitions"
    rounder.Base=(bridge,selected)
    rounder.Radius=g.FILLET
    body.Document.recompute()
    assert len(rounder.Shape.Solids)==1 and rounder.Shape.isValid()

def make(path):
    doc=App.newDocument("FR3CollarPalm")
    dims=doc.addObject("Spreadsheet::Sheet","Dimensions")
    dims.Label="Direct palm dimensions"
    dims.set("A1","Shoulder shaft spacing")
    dims.set("B1",f"{palm.SPACING} mm")
    dims.setAlias("B1","ShoulderSpacing")
    dims.setColumnWidth("A",200)
    body=doc.addObject("PartDesign::Body","Palm")
    body.Label="FastHand palm with reinforced FR3 collar"
    span=palm.SPACING
    holes=g.on_palm(g.ROBOT_HOLES,g.ROBOT_CLEARANCE)+[(0,g.CENTER_Y,g.WIRE_DIA/2)]
    bridge=add_pad(body,"Flat bridge and FR3 through holes",g.bridge_outline(span),holes,
                   g.BRIDGE_BOTTOM,g.SEAT_Z-g.BRIDGE_BOTTOM,"ShoulderSpacing",g.bridge_outline(span+1))
    round_transitions(body,bridge)
    turned=App.Placement(V(),App.Rotation(V(1,0,0),-90))
    for sign,side in ((-1,"Left"),(1,"Right")):
        x,t=sign*span/2,sign*(span+1)/2
        for level,face in ((palm.TOP,"drive"),(palm.BOTTOM-palm.PLATE,"idler")):
            add_pad(body,f"{side} {face} case mount",palm.ear_profile(x),palm.holes_at(palm.CASE_HOLES,x),
                    level,palm.PLATE,"ShoulderSpacing",palm.ear_profile(t),palm.holes_at(palm.CASE_HOLES,t),frame=turned)
    cut(body,"Four M6 head counterbores",g.on_palm(g.ROBOT_HOLES,g.COUNTERBORE),
        g.BRIDGE_BOTTOM,g.COUNTERBORE_DEPTH,True)
    cut(body,"Optional FR3 locator dia 6",g.on_palm([g.DOWEL],g.DOWEL_DIA),
        g.SEAT_Z,g.DOWEL_DEPTH,False)
    ring_profile=body.newObject("Sketcher::SketchObject","CollarProfile")
    ring_profile.Label="FR3 shallow collar diameters"
    ring_profile.Placement.Base=V(0,0,g.SEAT_Z)
    for diameter in (g.COLLAR_OD,g.COLLAR_ID):
        index=ring_profile.addGeometry(Part.Circle(V(0,g.CENTER_Y,0),V(0,0,1),diameter/2),False)
        constrain_point(ring_profile,index,3,(0,g.CENTER_Y),(0,g.CENTER_Y),None)
        ring_profile.addConstraint(Sketcher.Constraint("Radius",index,diameter/2))
    collar=body.newObject("PartDesign::Pad","Collar")
    collar.Label="Integrated 3 mm clearance collar"
    collar.Profile,collar.Length=ring_profile,g.COLLAR_HEIGHT
    doc.recompute()
    assert collar.Shape.isValid() and len(collar.Shape.Solids)==1
    if getattr(App,"GuiUp",False):
        import FreeCADGui as Gui
        for feature in body.Group:
            if hasattr(feature,"Visibility"): feature.Visibility=feature==body.Tip
        body.ViewObject.ShapeColor=(0.31,0.52,0.60)
        Gui.activeDocument().activeView().viewAxonometric()
        Gui.activeDocument().activeView().fitAll()
    doc.saveAs(str(path))
    return doc

if __name__=="__main__":
    make(Path(sys.argv[1]).resolve())
