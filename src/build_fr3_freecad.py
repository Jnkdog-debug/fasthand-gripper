"""Run with FreeCAD Python and pass the FCStd output path."""
from pathlib import Path
import sys

from build_freecad import App, Part, Sketcher, V, constrain_point
import fr3_layout as g

def circle_sketch(body,name,holes,face):
    sketch=body.newObject("Sketcher::SketchObject","Profile")
    sketch.Label=name
    sign=-1 if face=="palm" else 1
    if face=="palm":
        sketch.Placement=App.Placement(V(),App.Rotation(V(1,0,0),180))
    elif face=="robot":
        sketch.Placement.Base=V(0,0,g.THICKNESS)
        sketch.setExpression("Placement.Base.z","Dimensions.Thickness")
    for x,y,r in holes:
        center=(x,sign*y)
        i=sketch.addGeometry(Part.Circle(V(*center,0),V(0,0,1),r),False)
        constrain_point(sketch,i,3,center,center,None)
        sketch.addConstraint(Sketcher.Constraint("Radius",i,r))
    return sketch

def cut(body,label,holes,face,length):
    sketch=circle_sketch(body,label+" profile",holes,face)
    pocket=body.newObject("PartDesign::Pocket","Pocket")
    pocket.Label=label
    pocket.Profile=sketch
    if isinstance(length,str):
        pocket.setExpression("Length",length)
    else:
        pocket.Length=length
    body.Document.recompute()
    assert not pocket.Shape.isNull() and pocket.Shape.isValid(), label
    return pocket

def make(path):
    doc=App.newDocument("FrankaFR3FastHandAdapter")
    dims=doc.addObject("Spreadsheet::Sheet","Dimensions")
    dims.Label="Adapter dimensions (mm)"
    dims.setColumnWidth("A",190)
    for row,(label,key,value) in enumerate((
        ("Adapter outside diameter","Diameter",g.PLATE_OD),
        ("Adapter thickness","Thickness",g.THICKNESS),
    ),1):
        dims.set(f"A{row}",label)
        dims.set(f"B{row}",f"{value} mm")
        dims.setAlias(f"B{row}",key)

    body=doc.addObject("PartDesign::Body","Adapter")
    body.Label="FR3 to FastHand adapter"
    profile=circle_sketch(body,"Round blank",[(0,0,g.PLATE_OD/2)],"origin")
    profile.setExpression("Constraints[1]","Dimensions.Diameter / 2")
    pad=body.newObject("PartDesign::Pad","Blank")
    pad.Profile=profile
    pad.setExpression("Length","Dimensions.Thickness")
    doc.recompute()
    through=[(x,y,g.ROBOT_CLEARANCE/2) for x,y in g.ROBOT_HOLES]+[(0,0,g.WIRE_DIA/2)]
    cut(body,"FR3 M6 clearance and central passage",through,"palm","Dimensions.Thickness")
    cut(body,"FR3 screw head counterbores",[(x,y,g.COUNTERBORE/2) for x,y in g.ROBOT_HOLES],
        "palm",g.COUNTERBORE_DEPTH)
    cut(body,"M4 x 0.7 tap pilot holes, 8 mm full thread",
        [(x,y,g.PALM_TAP_DRILL/2) for x,y in g.PALM_HOLES],"palm",g.PALM_DRILL_DEPTH)
    cut(body,"FR3 optional locating dowel, dia 6 H7", [(*g.DOWEL,g.DOWEL_DIA/2)],"robot",g.DOWEL_DEPTH)
    if getattr(App,"GuiUp",False):
        import FreeCADGui as Gui
        for feature in body.Group:
            if hasattr(feature,"Visibility"):
                feature.Visibility=feature==body.Tip
        body.ViewObject.ShapeColor=(0.31,0.59,0.65)
        Gui.activeDocument().activeView().viewAxonometric()
        Gui.activeDocument().activeView().fitAll()
    doc.saveAs(str(path))
    return doc

if __name__=="__main__":
    make(Path(sys.argv[1]).resolve())
