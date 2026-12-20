"""Build and check transverse side frames between two deck faces."""

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopoDS import topods
from OCC.Core.TopTools import TopTools_ListOfShape

from jicang.hull_plane_facesV2 import face_area, make_clipping_face
from jicang.split_iges_face_by_edges import explore
from jicang.u_section_facesv3 import build_section_face

from .geometry import edge_contact_length
from .model import DeckBuild, FrameCase, FrameSide


def build_frame_sides(hull, frame: FrameCase, lower: DeckBuild, upper: DeckBuild, tolerance):
    # Offset the full hull section first, then trim at the deck elevations.
    # Offsetting the already trimmed shell would shift the ends off the deck planes.
    x = frame.x_mm
    section = build_section_face(hull, x, frame.depth_mm, tolerance)
    box = Bnd_Box()
    brepbndlib.AddOptimal(section.face, box, False, False)
    _, y_min, _, _, y_max, _ = box.Get()
    margin = max(frame.depth_mm, 10 * tolerance)
    lower_z, upper_z = lower.case.z_mm, upper.case.z_mm
    clip = make_clipping_face("x", (x, 0.0, lower_z), {
        "y": (y_min - margin, y_max + margin),
        "z": (lower_z, upper_z),
    })
    arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    arguments.Append(section.face)
    tools.Append(clip)
    common = BRepAlgoAPI_Common()
    common.SetArguments(arguments)
    common.SetTools(tools)
    common.SetFuzzyValue(tolerance)
    common.SetNonDestructive(True)
    common.Build()
    if not common.IsDone() or common.HasErrors() or common.Shape().IsNull():
        raise RuntimeError(f"{frame.id} 按甲板标高裁切失败。")

    sides = {}
    for item in explore(common.Shape(), TopAbs_FACE):
        face = topods.Face(item)
        if not BRepCheck_Analyzer(face).IsValid() or face_area(face) <= tolerance**2:
            raise RuntimeError(f"{frame.id} 裁切后得到无效强框面。")
        box.SetVoid()
        brepbndlib.AddOptimal(face, box, False, False)
        _, y_min, _, _, y_max, _ = box.Get()
        if y_max < -tolerance:
            side = "Y_NEG"
        elif y_min > tolerance:
            side = "Y_POS"
        else:
            raise RuntimeError(f"{frame.id} 裁切后的强框面跨过中线。")
        if side in sides:
            raise RuntimeError(f"{frame.id} 的 {side} 有多块强框面。")
        sides[side] = FrameSide(
            frame, side, face,
            edge_contact_length(face, lower.face, "z", lower_z, tolerance),
            edge_contact_length(face, upper.face, "z", upper_z, tolerance),
        )
    if set(sides) != {"Y_NEG", "Y_POS"}:
        raise RuntimeError(f"{frame.id} 未能生成两舷各一块强框面。")
    return sides["Y_NEG"], sides["Y_POS"]
