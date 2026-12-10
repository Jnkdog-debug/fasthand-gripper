"""Generate the FreeCAD master. Run with the FreeCAD Python interpreter."""
from pathlib import Path
import sys

try:
    import FreeCAD as App
except ImportError:
    sys.path.insert(0, str(Path(sys.executable).resolve().parent.parent / "lib"))
    import FreeCAD as App
import Part
import Sketcher
import layout as g

LENGTHS = {"ShoulderSpacing":86.0,"ProximalLength":57.0,"DistalLength":48.0,"PadThickness":3.0}
ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / "vendor" / "HD-1910-C001-20260902.stp"
V = App.Vector

def dimension(value, alias=None, coefficient=1):
    if alias is None:
        return f"{value:g} mm"
    offset = value - coefficient * LENGTHS[alias]
    return f"{coefficient:g} * Dimensions.{alias} + ({offset:g} mm)"

def alias_for_difference(value, moved, alias):
    coefficient = moved - value
    if abs(coefficient) > 1e-8:
        return dimension(value, alias, coefficient)
    return None

def constrain_point(sketch, index, point, xy, moved, alias):
    x,y = xy
    if x == y == 0 and moved == xy:
        sketch.addConstraint(Sketcher.Constraint("Coincident",index,point,-1,1))
        return
    for coordinate, target, varied, axis in zip(("X","Y"),xy,moved,(-2,-1)):
        expr = alias_for_difference(target,varied,alias)
        if target == 0 and expr is None:
            sketch.addConstraint(Sketcher.Constraint("PointOnObject",index,point,axis))
        else:
            k = sketch.addConstraint(Sketcher.Constraint("Distance"+coordinate,index,point,target))
            if expr:
                sketch.setExpression(f"Constraints[{k}]",expr)

def add_pad(body, label, points, holes, z, length, alias=None, moved_points=None, moved_holes=None, frame=None):
    sketch = body.newObject("Sketcher::SketchObject","Profile")
    sketch.Label = label + " profile"
    base = App.Placement(V(0,0,z), App.Rotation())
    sketch.Placement = frame * base if frame is not None else base
    moved_points = moved_points or points
    moved_holes = moved_holes or holes
    for i,(x,y) in enumerate(points):
        u,v = points[(i+1)%len(points)]
        sketch.addGeometry(Part.LineSegment(V(x,y,0),V(u,v,0)),False)
    for i,point in enumerate(points):
        sketch.addConstraint(Sketcher.Constraint("Coincident",i,2,(i+1)%len(points),1))
        constrain_point(sketch,i,1,point,moved_points[i],alias)
    for (x,y,r),(u,v,s) in zip(holes,moved_holes):
        i = sketch.addGeometry(Part.Circle(V(x,y,0),V(0,0,1),r),False)
        constrain_point(sketch,i,3,(x,y),(u,v),alias)
        k = sketch.addConstraint(Sketcher.Constraint("Radius",i,r))
        expr = alias_for_difference(r,s,alias)
        if expr:
            sketch.setExpression(f"Constraints[{k}]",expr)
    body.Document.recompute()
    previous = body.Tip
    pad = body.newObject("PartDesign::Pad","Pad")
    pad.Label, pad.Profile, pad.Length = label, sketch, length
    body.Document.recompute()
    if pad.Shape.isNull() or not pad.Shape.isValid() or len(pad.Shape.Solids) != 1:
        raise RuntimeError(f"{label} did not produce a valid solid: {pad.State}, {sketch.State}")
    if sketch.ViewObject:
        sketch.Visibility = False
        if previous and previous != sketch:
            previous.Visibility = False
    return pad

def drill_mount(body,label,y,length,radius):
    sketch=body.newObject("Sketcher::SketchObject","MountHoles")
    sketch.Label=label+" profile"
    sketch.Placement=App.Placement(V(0,y,0),App.Rotation(V(1,0,0),90))
    for x,z in g.TIP_MOUNT:
        i=sketch.addGeometry(Part.Circle(V(x,z,0),V(0,0,1),radius),False)
        constrain_point(sketch,i,3,(x,z),(x,z),None)
        sketch.addConstraint(Sketcher.Constraint("Radius",i,radius))
    body.Document.recompute()
    pocket=body.newObject("PartDesign::Pocket","Pocket")
    pocket.Label,pocket.Profile,pocket.Length=label,sketch,length
    body.Document.recompute()
    assert pocket.Shape.isValid() and len(pocket.Shape.Solids)==1, label

def add_body(parent,name):
    body = parent.newObject("PartDesign::Body","Body")
    body.Label = name
    return body

def add_servo(parent,name,solid,color):
    obj=parent.newObject("Part::Feature","Servo")
    obj.Label,obj.Shape=name,solid
    if obj.ViewObject:
        obj.ViewObject.ShapeColor=color
    return obj

def place_axis(group,alias,value,hand):
    group.Placement.Rotation = App.Rotation(V(0,0,1), value)
    group.setExpression("Placement.Rotation.Angle",f"{-hand:d} * Dimensions.{alias}")

def make(destination):
    doc=App.newDocument("HD1910GripperV02")
    dims=doc.addObject("Spreadsheet::Sheet","Dimensions")
    dims.Label="Gripper parameters (mm, deg)"
    dims.set("A1","Parameter")
    dims.set("B1","Value")
    dims.setColumnWidth("A",190)
    parameters = dict(LENGTHS, LShoulder=0, RShoulder=0, LElbow=0, RElbow=0)
    for row,(name,value) in enumerate(parameters.items(),2):
        dims.set(f"A{row}",name)
        dims.set(f"B{row}",f"{value:g} {'mm' if name in LENGTHS else 'deg'}")
        dims.setAlias(f"B{row}",name)

    assembly=doc.addObject("App::Part","Gripper")
    assembly.Label="HD1910 dual-finger gripper V0.2"
    width, upper, lower, pad = LENGTHS.values()
    base=add_body(assembly,"Palm crossbar")
    add_pad(base,"Palm plate and clearance holes",g.base_outline(width),g.base_holes(width),g.CASE_FACE,
            g.CARRIER_T,"ShoulderSpacing",g.base_outline(width+1),g.base_holes(width+1))
    original = Part.read(str(SOURCE)).Solids
    def is_rotor(solid):
        box=solid.BoundBox
        return g.rotor_component((box.XMin,box.XMax,box.YMin,box.YMax,box.ZMin,box.ZMax))
    moving=[item for item in original if is_rotor(item)]
    stationary=[item for item in original if not is_rotor(item)]
    assert len(moving)==5 and len(stationary)==9
    servo=Part.makeCompound(stationary)
    rotor=Part.makeCompound(moving)
    for side,hand in (("L",1),("R",-1)):
        shift=f"{-hand/2:g} * Dimensions.ShoulderSpacing"
        shoulder=add_servo(assembly,f"{side} shoulder servo",servo,(0.73,0.31,0.26))
        shoulder.setExpression("Placement.Base.x",shift)

        arm=assembly.newObject("App::Part",side+"Shoulder")
        arm.Label=f"{side} shoulder joint"
        arm.setExpression("Placement.Base.x",shift)
        place_axis(arm,side+"Shoulder",0,hand)

        add_servo(arm,f"{side} shoulder dual horn set",rotor,(0.6,0.66,0.7))
        body=add_body(arm,f"{side} proximal link")
        add_pad(body,"Proximal plate and horn interface",g.proximal_outline(upper),g.proximal_holes(upper),
                g.HORN_FACE,g.CARRIER_T,"ProximalLength",g.proximal_outline(upper+1),g.proximal_holes(upper+1))

        rear=add_body(arm,f"{side} proximal rear cheek")
        add_pad(rear,"Idler horn plate",g.proximal_rear_outline(),g.HORN_HOLES+g.SPACER_HOLES,
                g.IDLER_FACE-g.CHEEK_T,g.CHEEK_T)
        for i,(x,y,r) in enumerate(g.SPACER_HOLES,1):
            spacer=arm.newObject("Part::Feature",f"Spacer{side}{i}")
            spacer.Label=f"{side} cross spacer {i}"
            seat=V(x,y,g.IDLER_FACE)
            height=g.HORN_FACE-g.IDLER_FACE
            spacer.Shape=Part.makeCylinder(g.SPACER_RADIUS,height,seat).cut(Part.makeCylinder(r,height,seat))

        servo_elbow=add_servo(arm,f"{side} elbow servo",servo,(0.73,0.31,0.26))
        servo_elbow.Placement.Base = V(0,upper,g.ELBOW_LEVEL)
        servo_elbow.setExpression("Placement.Base.y","Dimensions.ProximalLength")
        elbow=arm.newObject("App::Part",side+"Elbow")
        elbow.Label=f"{side} elbow joint"
        elbow.Placement.Base=V(0,upper,g.ELBOW_LEVEL)
        elbow.setExpression("Placement.Base.y","Dimensions.ProximalLength")
        place_axis(elbow,side+"Elbow",0,hand)

        add_servo(elbow,f"{side} elbow dual horn set",rotor,(0.6,0.66,0.7))
        yoke=add_body(elbow,f"{side} distal U yoke")
        add_pad(yoke,"Drive horn ear",g.distal_ear_outline(),g.HORN_HOLES,g.HORN_FACE,g.FINGER_T)
        add_pad(yoke,"U crossbar",g.distal_bridge_outline(),[],g.IDLER_FACE,g.HORN_FACE-g.IDLER_FACE)
        add_pad(yoke,"Idler horn ear",g.distal_ear_outline(),g.HORN_HOLES,g.IDLER_FACE-g.CHEEK_T,g.CHEEK_T)
        drill_mount(yoke,"Finger clearance holes",g.U_BRIDGE_START,g.U_BRIDGE_END-g.U_BRIDGE_START,1.3)
        finger=add_body(elbow,f"{side} finger tip")
        add_pad(finger,"Finger projection",g.tip_outline(lower,hand),[],g.IDLER_FACE,g.HORN_FACE-g.IDLER_FACE,
                "DistalLength",g.tip_outline(lower+1,hand))
        drill_mount(finger,"Finger pilot holes",g.U_BRIDGE_END,7,1.05)

        # The second shape can change thickness in X and follow the distal length in Y.
        contact=add_body(elbow,f"{side} grip pad")
        p=g.pad_outline(lower,hand,pad)
        leaf=add_pad(contact,"Replaceable grip pad",p,[],g.IDLER_FACE,g.HORN_FACE-g.IDLER_FACE,"PadThickness",
                     g.pad_outline(lower,hand,pad+1))
        contact.setExpression("Placement.Base.y",f"Dimensions.DistalLength - {lower:g} mm")
        if leaf.ViewObject:
            leaf.ViewObject.ShapeColor=(0.04,0.57,0.53)

    doc.recompute()
    if getattr(App, "GuiUp", False):
        import FreeCADGui as Gui
        for body in (ob for ob in doc.Objects if ob.TypeId=="PartDesign::Body"):
            for feature in body.Group:
                if hasattr(feature,"Visibility"):
                    feature.Visibility=feature==body.Tip
            body.Visibility=True
            if "pad" in body.Label:
                body.ViewObject.ShapeColor=(0.04,0.57,0.53)
            else:
                body.ViewObject.ShapeColor=(0.35,0.47,0.58)
        view=Gui.activeDocument().activeView()
        view.viewAxonometric()
        view.fitAll()
    doc.saveAs(str(destination))
    return doc

if __name__=="__main__":
    make(Path(sys.argv[1]).resolve())
