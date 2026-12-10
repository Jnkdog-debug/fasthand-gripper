"""Installation preview using the vendor camera and original finger geometry."""

from pathlib import Path

import build123d as bd
from cad import model, step

import gemini_layout as g
from fr3_collar import fr3_collar_fit
from gemini_mount import camera_frame, gemini305_bracket, label, palm_with_gemini305_mount

CAMERA_STEP = Path(__file__).resolve().parent.parent / "vendor" / "Orbbec_Gemini305_V1.1.stp"


def camera_vendor_to_local():
    # The vendor file is tilted slightly in its XZ plane. Use its rear contact
    # plane and measure the horizontal axis from the rear M3 pair.
    rear = bd.Plane(
        origin=(18.348755024054, 23.07670338835, -17.17807344756),
        x_dir=(-0.999998979613434, 0, -0.0014285559460190487),
        z_dir=(0, 1, 0),
    )
    return rear.location.inverse()


@model
def gemini305_camera_fit():
    tree = fr3_collar_fit().shape
    fingers = [p for p in tree.children if p.bounding_box().min.Z < -90]
    assert len(fingers) == 2
    vendor = step.read(CAMERA_STEP)
    pose = camera_frame() * camera_vendor_to_local()
    housing, *lenses = sorted(vendor.solids(), key=lambda part: -part.volume)
    assert len(lenses) == 2
    camera = bd.Compound(
        children=[
            label(pose * housing, "Gemini 305 enclosure", "#3b4149"),
            *[label(pose * lens, f"Gemini 305 lens {i}", "#253a55") for i, lens in enumerate(lenses, 1)],
        ],
        label="Orbbec Gemini 305 USB (official CAD)",
    )
    return bd.Compound(
        children=[palm_with_gemini305_mount().shape, *fingers, gemini305_bracket().shape, camera],
        label="FastHand FR3 with Gemini 305",
    )


if __name__ == "__main__":
    gemini305_camera_fit()
