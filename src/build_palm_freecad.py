"""Open with FreeCAD Python and pass the FCStd output path."""
from pathlib import Path
import sys
from build_freecad import App, add_pad
import palm_layout as g

def make(destination):
    doc=App.newDocument("FastHandPalm")
    dims=doc.addObject("Spreadsheet::Sheet","Dimensions")
    dims.Label="Palm dimensions"
    dims.set("A1","Shoulder axis spacing")
    dims.set("B1",f"{g.SPACING:g} mm")
    dims.setAlias("B1","ShoulderSpacing")
    dims.setColumnWidth("A",180)
    body=doc.addObject("PartDesign::Body","Palm")
    body.Label="Palm with solid bridge"
    span=g.SPACING
    add_pad(body,"Solid bridge and vertical mounting bores",g.bridge_profile(span),g.WRIST_HOLES,
            g.BRIDGE_BOTTOM,g.BRIDGE_TOP-g.BRIDGE_BOTTOM,"ShoulderSpacing",g.bridge_profile(span+1))
    turn_down=App.Placement(App.Vector(),App.Rotation(App.Vector(1,0,0),-90))
    for sign,side in ((-1,"Left"),(1,"Right")):
        x=sign*span/2
        moved=sign*(span+1)/2
        for level,face in ((g.TOP,"Drive side"),(g.BOTTOM-g.PLATE,"Idler side")):
            add_pad(body,f"{side} {face} mounting ear",g.ear_profile(x),g.holes_at(g.CASE_HOLES,x),level,g.PLATE,
                    "ShoulderSpacing",g.ear_profile(moved),g.holes_at(g.CASE_HOLES,moved), frame=turn_down)
    add_pad(body,"Wrist mounting face",g.WRIST_PROFILE,g.WRIST_HOLES,g.BRIDGE_TOP,g.WRIST_HEIGHT)
    doc.recompute()
    if getattr(App,"GuiUp",False):
        import FreeCADGui as Gui
        for feature in body.Group:
            if hasattr(feature,"Visibility"):
                feature.Visibility=feature==body.Tip
        body.ViewObject.ShapeColor=(0.40,0.50,0.58)
        Gui.activeDocument().activeView().viewAxonometric()
        Gui.activeDocument().activeView().fitAll()
    doc.saveAs(str(destination))
    return doc

if __name__=="__main__":
    make(Path(sys.argv[1]).resolve())
