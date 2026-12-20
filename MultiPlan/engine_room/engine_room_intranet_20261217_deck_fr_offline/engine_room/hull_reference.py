"""Generate display geometry from inward offsets of the hull sections."""

from __future__ import annotations

from typing import TYPE_CHECKING

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepTools import BRepTools_WireExplorer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCC.Core.TopTools import TopTools_ListOfShape

from jicang.fine1010 import get_edge_points
from jicang.platform_compartment_linesV2 import edge_length, unique_subshapes
from jicang.u_section_facesv3 import SectionError, build_section_face, face_area

from .geometry import compound
from .model import Component

if TYPE_CHECKING:
    from .model import FrameSide, HullInwardReferenceCase


def _boolean(operation, argument, tool, station, tolerance):
    arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    arguments.Append(argument)
    tools.Append(tool)
    operation.SetArguments(arguments)
    operation.SetTools(tools)
    operation.SetFuzzyValue(tolerance)
    operation.SetNonDestructive(True)
    operation.Build()
    result = operation.Shape()
    if not operation.IsDone() or operation.HasErrors() or result.IsNull():
        raise SectionError(f"{station} 的内缩带面与强框拆分失败。")
    return result


def _piece_order(face):
    box = Bnd_Box()
    brepbndlib.AddOptimal(face, box, False, False)
    _, y_min, z_min, _, y_max, z_max = box.Get()
    return z_min, y_min, z_max, y_max


def _band_pieces(section, attributes, frame_sides):
    station = attributes["station_id"]
    tolerance = attributes["tolerance_mm"]
    full_area = face_area(section.face)
    remaining = (section.face,)
    reserved_area = overlap_area = frame_area = 0.0
    if frame_sides:
        frames = compound(side.face for side in frame_sides)
        if any(abs(side.case.x_mm - section.x) > tolerance for side in frame_sides):
            raise SectionError(f"{station} 的内缩带面与强框不在同一肋位。")
        reserved = _boolean(BRepAlgoAPI_Common(), section.face, frames, station, tolerance)
        reserved_area = sum(face_area(face) for face in unique_subshapes(reserved, TopAbs_FACE))
        frame_area = sum(face_area(side.face) for side in frame_sides)
        cut = _boolean(BRepAlgoAPI_Cut(), section.face, frames, station, tolerance)
        remaining = tuple(sorted(unique_subshapes(cut, TopAbs_FACE), key=_piece_order))
        if remaining:
            overlap = _boolean(BRepAlgoAPI_Common(), compound(remaining), frames, station, tolerance)
            overlap_area = sum(face_area(face) for face in unique_subshapes(overlap, TopAbs_FACE))

    areas = tuple(face_area(face) for face in remaining)
    if any(area <= tolerance**2 or not BRepCheck_Analyzer(face).IsValid()
           for face, area in zip(remaining, areas)):
        raise SectionError(f"{station} 的内缩带面拆分出无效面。")
    remaining_area = sum(areas)
    balance_error = abs(full_area - frame_area - remaining_area)
    if frame_sides:
        perimeter = sum(edge_length(edge) for edge in unique_subshapes(section.face, TopAbs_EDGE))
        area_tolerance = perimeter * tolerance
        if (abs(frame_area - reserved_area) > area_tolerance or balance_error > area_tolerance
                or overlap_area > tolerance**2):
            raise SectionError(f"{station} 的完整内缩带面不能由强框和剩余带面无重叠地还原。")
    metrics = {
        **attributes,
        "geometry_type": "face",
        "band_area_mm2": full_area,
        "reserved_frame_area_mm2": reserved_area,
        "remaining_band_area_mm2": remaining_area,
        "frame_area_mm2": frame_area,
        "remaining_frame_overlap_mm2": overlap_area,
        "area_balance_error_mm2": balance_error,
        "frame_ids": [side.id for side in frame_sides],
    }
    return tuple(
        Component(f"HULL-INWARD-{station}-BAND-P{index:02d}", "hull_inward_band", face,
                  {**metrics, "area_mm2": area, "piece_number": index, "piece_count": len(remaining)})
        for index, (face, area) in enumerate(zip(remaining, areas), 1)
    )


def build_hull_inward_reference(hull, case: HullInwardReferenceCase, *,
                                replaced_by_bulkheads: tuple[str, ...] = (),
                                frame_sides: tuple[FrameSide, ...] = ()) -> tuple[Component, ...]:
    components = []
    replaced = set(replaced_by_bulkheads)
    for station_id, x in case.stations:
        if case.show_full_bands and station_id in replaced:
            continue
        failures = []
        for tolerance in case.tolerances_mm:
            try:
                section = build_section_face(hull, x, case.offset_mm, tolerance)
            except SectionError as exc:
                failures.append(f"{tolerance:g} mm：{exc}")
            else:
                break
        else:
            raise SectionError(f"{station_id}（X={x:g} mm）的船壳内缩失败。" + "；".join(failures))

        attributes = {
            "station_id": station_id,
            "x_mm": x,
            "offset_mm": case.offset_mm,
            "tolerance_mm": tolerance,
            "purpose": "reference",
        }
        if case.show_full_bands:
            components.extend(_band_pieces(
                section, attributes, tuple(side for side in frame_sides if side.case.station_id == station_id),
            ))
            continue
        # Follow the connected U-shaped wire so the segment IDs follow the contour.
        explorer = BRepTools_WireExplorer(section.inner_wire)
        index = 0
        while explorer.More():
            index += 1
            edge = explorer.Current()
            components.append(Component(
                f"HULL-INWARD-{station_id}-C{index:03d}", "hull_inward_contour", edge,
                {
                    **attributes,
                    "geometry_type": "edge",
                    "endpoints_mm": sorted(point.Coord() for point in get_edge_points(edge)),
                },
            ))
            explorer.Next()
        if index == 0:
            raise SectionError(f"{station_id}（X={x:g} mm）的船壳内缩轮廓为空。")

        if station_id == case.sample_face_station_id:
            components.append(Component(
                f"HULL-INWARD-{station_id}-FACE", "hull_inward_sample_face", section.face,
                {**attributes, "geometry_type": "face", "area_mm2": section.area},
            ))
    return tuple(components)
