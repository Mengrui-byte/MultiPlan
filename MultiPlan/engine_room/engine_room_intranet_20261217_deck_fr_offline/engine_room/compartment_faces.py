"""Give each physical coplanar compartment area a single owner."""

from dataclasses import dataclass
from math import isclose, isfinite

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCC.Core.GProp import GProp_GProps
from OCC.Core.Precision import precision
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import TopoDS_Face, topods
from OCC.Core.gp import gp_Pln, gp_Trsf, gp_Vec

from jicang.apply_openings import boolean_result, face_properties
from jicang.platform_compartment_linesV2 import bounding_box, planar_surface, same_plane, unique_subshapes


SLAB_DEPTH_MM = 10.0
SLAB_BOOLEAN_TOLERANCE_MM = 1e-5


@dataclass(frozen=True)
class CompartmentFace:
    id: str
    source_id: str
    source_index: int
    face: TopoDS_Face


@dataclass(frozen=True)
class _MeasuredFace:
    face: TopoDS_Face
    plane: gp_Pln | None
    box: Bnd_Box
    area: float
    centre: tuple[float, float, float]


@dataclass(frozen=True)
class _Cutter:
    id: str
    source_id: str
    kind: str
    geometry: _MeasuredFace


def _measure(face, tolerance, label):
    if face.IsNull() or not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError(f"{label} 的舱室面无效。")
    area, centre = face_properties(face)
    if not isfinite(area) or area <= tolerance**2:
        raise RuntimeError(f"{label} 的舱室面面积无效。")
    plane = planar_surface(face, min(tolerance, precision.Confusion()))
    return _MeasuredFace(face, plane, bounding_box(face, tolerance), area, centre)


def _same_area(first, second, tolerance):
    return isclose(first, second, rel_tol=1e-8, abs_tol=tolerance**2)


def _coplanar_candidate(first, second, tolerance):
    return (
        first.plane is not None
        and not first.box.IsOut(second.box)
        and same_plane(first.plane, second.plane, min(tolerance, precision.Confusion()))
    )


def _solid_volume(shape, label):
    props = GProp_GProps()
    brepgprop.VolumeProperties(shape, props, True)
    volume = props.Mass()
    if not isfinite(volume) or volume < 0:
        raise RuntimeError(f"{label} 得到无效薄实体体积。")
    return volume


def _make_slab(face, direction, depth, label):
    prism = BRepPrimAPI_MakePrism(face, direction.Multiplied(depth), True)
    if not prism.IsDone():
        raise RuntimeError(f"{label} 薄实体生成失败。")
    slab = prism.Shape()
    if slab.ShapeType() != TopAbs_SOLID or not BRepCheck_Analyzer(slab).IsValid():
        raise RuntimeError(f"{label} 薄实体无效。")
    return slab


def _face_normal(face, plane):
    normal = gp_Vec(plane.Axis().Direction())
    return normal.Reversed() if face.Orientation() == TopAbs_REVERSED else normal


def _coplanar_slabs(piece, cutter, label):
    plane = piece.plane
    normal = gp_Vec(plane.Axis().Direction())
    source_slab = _make_slab(piece.face, normal, SLAB_DEPTH_MM, label)
    # Let the cutter pass both ends of the source slab so their caps never
    # coincide. Align the cutter to the source only after the coplanar check.
    plane_offset = gp_Vec(cutter.plane.Location(), plane.Location()).Dot(normal)
    transform = gp_Trsf()
    transform.SetTranslation(normal.Multiplied(plane_offset - SLAB_DEPTH_MM))
    tool_face = topods.Face(BRepBuilderAPI_Transform(cutter.face, transform, True).Shape())
    tool_slab = _make_slab(tool_face, normal, 3 * SLAB_DEPTH_MM, label)
    return source_slab, tool_slab


def _slab_overlap_area(source_slab, tool_slab, tolerance, label):
    fuzzy = min(tolerance, SLAB_BOOLEAN_TOLERANCE_MM)
    overlap = boolean_result(BRepAlgoAPI_Common(), source_slab, tool_slab, fuzzy, label)
    return _solid_volume(overlap, label) / SLAB_DEPTH_MM


def _subtract_coplanar_slabs(piece, cutter, tolerance, label):
    """Cut a coplanar source via prisms, returning caps on its original plane."""
    source_slab, tool_slab = _coplanar_slabs(piece, cutter, label)
    overlap_area = _slab_overlap_area(source_slab, tool_slab, tolerance, label)
    if overlap_area <= tolerance**2:
        return None

    fuzzy = min(tolerance, SLAB_BOOLEAN_TOLERANCE_MM)
    cut = boolean_result(BRepAlgoAPI_Cut(), source_slab, tool_slab, fuzzy, label)
    if not BRepCheck_Analyzer(cut).IsValid():
        raise RuntimeError(f"{label} 薄实体扣除结果无效。")
    solids = TopExp_Explorer(cut, TopAbs_SOLID)
    retained = []
    plane = piece.plane
    reference_normal = _face_normal(piece.face, plane)
    while solids.More():
        for face in unique_subshapes(solids.Current(), TopAbs_FACE):
            cap_plane = planar_surface(face, tolerance)
            if same_plane(plane, cap_plane, tolerance):
                if _face_normal(face, cap_plane).Dot(reference_normal) < 0:
                    face = topods.Face(face.Reversed())
                retained.append(_measure(face, tolerance, label))
        solids.Next()

    remaining_area = sum(face.area for face in retained)
    area_error = max(tolerance**2, piece.area * 1e-8)
    check_limit = max(tolerance**2, piece.area * 1e-5)
    cut_area = _solid_volume(cut, label) / SLAB_DEPTH_MM
    if (abs(remaining_area - cut_area) > check_limit
            or abs(piece.area - (remaining_area + overlap_area)) > check_limit):
        raise RuntimeError(
            f"{label} 面积核对失败。原面 {piece.area:.6f}、重合 {overlap_area:.6f}、"
            f"剩余薄实体 {cut_area:.6f}、保留端面 {remaining_area:.6f} mm²。"
        )
    if retained and _slab_overlap_area(cut, tool_slab, tolerance, label) > area_error:
        raise RuntimeError(f"{label} 薄实体扣除后仍有正面积重合。")
    return retained, overlap_area


def _subtract(pieces, cutter, tolerance, source_id, slab_cuts):
    retained, removed_area = [], 0.0
    label = f"{source_id} 与 {cutter.id} 的共面扣除"
    for piece in pieces:
        if not _coplanar_candidate(piece, cutter.geometry, tolerance):
            retained.append(piece)
            continue
        slab_result = _subtract_coplanar_slabs(piece, cutter.geometry, tolerance, label)
        if slab_result is None:
            retained.append(piece)
            continue
        measured, overlap_area = slab_result
        remaining_area = sum(item.area for item in measured)
        actual_removed = piece.area - remaining_area
        if actual_removed <= tolerance**2:
            raise RuntimeError(f"{label} 已确认重合，但薄实体未得到有效扣除面积。")
        retained.extend(measured)
        removed_area += actual_removed
        slab_cuts.append({
            "source_id": source_id,
            "cutter_id": cutter.id,
            "slab_depth_mm": SLAB_DEPTH_MM,
            "tolerance_mm": tolerance,
            "boolean_tolerance_mm": min(tolerance, SLAB_BOOLEAN_TOLERANCE_MM),
            "overlap_area_mm2": overlap_area,
            "removed_area_mm2": actual_removed,
            "retained_area_mm2": remaining_area,
        })
    return retained, removed_area


def _check_no_overlap(piece, other, tolerance, label):
    if _coplanar_candidate(piece, other, tolerance):
        slabs = _coplanar_slabs(piece, other, label)
        if _slab_overlap_area(*slabs, tolerance, label) > tolerance**2:
            raise RuntimeError(f"{label} 仍有正面积重合。")


def _check_retained(pieces, cutters, tolerance, source_id):
    for index, piece in enumerate(pieces):
        for cutter in cutters:
            label = f"{source_id} 与 {cutter.id} 的共面扣除复核"
            _check_no_overlap(piece, cutter.geometry, tolerance, label)
        for other in pieces[:index]:
            label = f"{source_id} 余下分片的重合复核"
            _check_no_overlap(piece, other, tolerance, label)


def deduplicate_compartment_faces(compartments, priority_plates, tolerance):
    """Return owned face pieces in source order and an audit of every overlap.

    `compartments` supplies (room_id, faces), and `priority_plates` supplies
    (component_id, bounded shape). Priority plates keep their geometry. Rooms
    are processed from larger to smaller face area, with source ID as tie-break.
    """
    if not isfinite(tolerance) or tolerance <= 0:
        raise ValueError("舱室面去重容差须为有限正数。")

    cutters = []
    for plate_id, shape in priority_plates:
        for face in unique_subshapes(shape, TopAbs_FACE):
            cutters.append(_Cutter(plate_id, plate_id, "priority_plate", _measure(face, tolerance, plate_id)))

    sources, room_indices = [], {}
    for room_id, faces in compartments:
        if room_id in room_indices:
            raise ValueError(f"舱室编号重复 {room_id}。")
        room_indices[room_id] = []
        for index, face in enumerate(faces):
            source_id = f"{room_id}-FACE-{index + 1:03d}"
            sources.append((room_id, index, source_id, _measure(face, tolerance, source_id)))

    events, overlaps, slab_cuts = [], [], []
    counts = {"source_faces": len(sources), "retained_faces": 0,
              "fully_removed_faces": 0, "partially_trimmed_faces": 0, "overlap_events": 0}
    source_total = sum(geometry.area for _, _, _, geometry in sources)
    retained_total = 0.0
    # Equivalent CAD faces can differ in their last floating-point digits.
    sources.sort(key=lambda row: (-float(f"{row[3].area:.12g}"), row[2]))
    for room_id, source_index, source_id, original in sources:
        pieces, deductions = [original], []
        for cutter in cutters:
            if not pieces:
                break
            pieces, area = _subtract(pieces, cutter, tolerance, source_id, slab_cuts)
            if area > tolerance**2:
                deductions.append((cutter, area))

        _check_retained(pieces, cutters, tolerance, source_id)
        pieces.sort(key=lambda item: (item.box.Get(), item.centre, item.area))
        records = []
        for number, piece in enumerate(pieces, 1):
            face_id = source_id if len(pieces) == 1 else f"{source_id}-P{number:02d}"
            records.append(CompartmentFace(face_id, source_id, source_index, piece.face))
            cutters.append(_Cutter(face_id, source_id, "compartment_surface", piece))
        room_indices[room_id].extend(records)
        counts["retained_faces"] += len(records)
        retained_area = sum(piece.area for piece in pieces)
        retained_total += retained_area

        if deductions:
            removed_area = sum(area for _, area in deductions)
            if not _same_area(original.area, retained_area + removed_area, tolerance):
                raise RuntimeError(f"{source_id} 的累计扣除面积与保留面积不一致。")
            status = "partially_trimmed" if records else "fully_removed"
            counts[f"{status}_faces"] += 1
            source_record = {
                "room_id": room_id, "source_id": source_id, "source_index": source_index,
                "status": status, "source_area_mm2": original.area,
                "source_retained_area_mm2": retained_area, "source_removed_area_mm2": removed_area,
                "remaining_face_ids": [record.id for record in records],
            }
            overlaps.append({**source_record, "cutter_ids": sorted({cutter.id for cutter, _ in deductions})})
            events.extend({
                **source_record, "cutter_id": cutter.id, "cutter_source_id": cutter.source_id,
                "cutter_kind": cutter.kind, "cutter_area_mm2": cutter.geometry.area,
                "removed_area_mm2": area,
            } for cutter, area in deductions)

    counts["overlap_events"] = len(events)
    removed_total = sum(event["removed_area_mm2"] for event in events)
    if not _same_area(source_total, retained_total + removed_total, tolerance):
        raise RuntimeError("舱室面去重后的总面积核对失败。")
    report = {
        "counts": counts, "source_area_mm2": source_total, "retained_area_mm2": retained_total,
        "removed_area_mm2": removed_total, "sources_with_overlap": overlaps, "events": events,
    }
    if slab_cuts:
        report["coplanar_slab_cuts"] = slab_cuts
    return {
        room_id: tuple(sorted(records, key=lambda item: item.source_index))
        for room_id, records in room_indices.items()
    }, report
