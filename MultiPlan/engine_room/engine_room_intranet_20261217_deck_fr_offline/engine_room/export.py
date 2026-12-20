"""Persist the shared geometry and verify the IGES preview."""

from collections import Counter
from math import dist, isclose, isfinite
from pathlib import Path

from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.BRepTools import breptools
from OCC.Core.GeomAbs import GeomAbs_Circle
from OCC.Core.GProp import GProp_GProps
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IGESData import IGESData_IGESEntity
from OCC.Core.TCollection import TCollection_HAsciiString
from OCC.Core.TopAbs import (
    TopAbs_COMPOUND, TopAbs_COMPSOLID, TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL,
    TopAbs_SOLID, TopAbs_VERTEX, TopAbs_WIRE,
)
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import topods
from OCC.Core.TransferBRep import transferbrep

from jicang.fine1010 import get_edge_points
from jicang.platform_compartment_linesV2 import edge_length
from jicang.split_iges_face_by_edges import explore

from .geometry import compound, edge_contact_length, inner_wires
from .model import BeamWeb, Component, CompartmentBuild, DeckBuild, FrameSide
from .scene import collect_components


def edge_endpoints(edge):
    return sorted((point.X(), point.Y(), point.Z()) for point in get_edge_points(edge))


def circular_radii(wires):
    radii = []
    for wire in wires:
        for item in explore(wire, TopAbs_EDGE):
            curve = BRepAdaptor_Curve(topods.Edge(item))
            if curve.GetType() == GeomAbs_Circle:
                radii.append(curve.Circle().Radius())
    return sorted(radii)


def face_properties(face):
    properties = GProp_GProps()
    # Adaptive integration keeps the area comparison stable when IGES reorders spline edges.
    brepgprop.SurfaceProperties(face, properties, 1e-10)
    return properties.Mass(), properties.CentreOfMass().Coord()


def match_face(faces, original, component_id, tolerance):
    expected_area, expected_center = face_properties(original)
    for index, face in enumerate(faces):
        area, center = face_properties(face)
        if dist(center, expected_center) <= tolerance and isclose(area, expected_area, rel_tol=1e-8):
            return faces.pop(index), area, center
    raise RuntimeError(f"IGS 回读后 {component_id} 的面位置或面积变化。")


def contour_samples_match(original, imported, tolerance):
    curve = BRepAdaptor_Curve(original)
    start, end = curve.FirstParameter(), curve.LastParameter()
    for fraction in (0.25, 0.5, 0.75):
        point = curve.Value(start + fraction * (end - start))
        vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
        gap = BRepExtrema_DistShapeShape(vertex, imported)
        if not gap.IsDone() or gap.Value() > tolerance:
            return False
    return True


def verify_preview(path: Path, builds: tuple[DeckBuild, ...], tolerance: float,
                   frame_sides: tuple[FrameSide, ...] = (), beam_webs: tuple[BeamWeb, ...] = (),
                   compartments: tuple[CompartmentBuild, ...] = (),
                   *, reference_components: tuple[Component, ...] = ()) -> dict:
    reader = IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError("无法回读预览 IGS。")
    lines = [line for build in builds for line in build.lines]
    lines.extend(line for room in compartments for line in room.lines)
    reference_faces = [item for item in reference_components if item.shape.ShapeType() == TopAbs_FACE]
    reference_edges = [item for item in reference_components if item.shape.ShapeType() == TopAbs_EDGE]
    if len(reference_faces) + len(reference_edges) != len(reference_components):
        raise ValueError("内缩参考几何须为独立的面或边。")
    root_count = reader.NbRootsForTransfer()
    face_count = len(builds) + len(frame_sides) + len(beam_webs) + sum(len(room.faces) for room in compartments)
    face_count += len(reference_faces)
    edge_count = len(lines) + len(reference_edges)
    if root_count != face_count + edge_count or reader.TransferRoots() != root_count:
        raise RuntimeError("预览 IGS 必须将每块板面和每段线保存为独立根实体。")
    shape = reader.OneShape()
    faces = [topods.Face(item) for item in explore(shape, TopAbs_FACE)]
    if len(faces) != face_count or not BRepCheck_Analyzer(shape).IsValid():
        raise RuntimeError("IGS 回读后的面数量或几何有效性不符。")

    plates = []
    readback_decks = {}
    for build in builds:
        panel_id = build.case.panel_id
        face, area, center = match_face(faces, build.face, panel_id, tolerance)
        readback_decks[panel_id] = (face, build.case.z_mm)
        holes = inner_wires(face)
        expected_holes = inner_wires(build.face)
        radii, expected_radii = circular_radii(holes), circular_radii(expected_holes)
        if len(holes) != len(expected_holes) or len(radii) != len(expected_radii) or any(
            abs(actual - expected) > tolerance for actual, expected in zip(radii, expected_radii)
        ):
            raise RuntimeError(f"IGS 回读后 {build.case.panel_id} 的孔数或孔边圆弧变化。")
        plates.append({
            "panel_id": panel_id,
            "z_mm": center[2],
            "plate_area_mm2": area,
            "inner_wires": len(holes),
            "opening_arc_radii_mm": radii,
            "line_segments": dict(Counter(line.kind for line in build.lines)),
        })

    frames = []
    readback_frames = {}
    for side in frame_sides:
        face, area, _ = match_face(faces, side.face, side.id, tolerance)
        readback_frames[side.id] = face
        lower, lower_z = readback_decks[side.case.lower_panel_id]
        upper, upper_z = readback_decks[side.case.upper_panel_id]
        lower_length = edge_contact_length(face, lower, "z", lower_z, tolerance)
        upper_length = edge_contact_length(face, upper, "z", upper_z, tolerance)
        if (abs(lower_length - side.lower_contact_mm) > tolerance
                or abs(upper_length - side.upper_contact_mm) > tolerance):
            raise RuntimeError(f"IGS 回读后 {side.id} 的端部接合长度变化。")
        frames.append({
            "id": side.id, "area_mm2": area,
            "lower_contact_mm": lower_length, "upper_contact_mm": upper_length,
        })

    beams = []
    for web in beam_webs:
        face, area, _ = match_face(faces, web.face, web.case.id, tolerance)
        deck, deck_z = readback_decks[web.case.panel_id]
        frame = readback_frames[web.frame_side.id]
        deck_length = edge_contact_length(face, deck, "z", deck_z, tolerance)
        frame_length = edge_contact_length(face, frame, "x", web.frame_side.case.x_mm, tolerance)
        if (abs(deck_length - web.deck_contact_mm) > tolerance
                or abs(frame_length - web.frame_contact_mm) > tolerance):
            raise RuntimeError(f"IGS 回读后 {web.case.id} 的接合长度变化。")
        beams.append({
            "id": web.case.id, "area_mm2": area,
            "deck_contact_mm": deck_length, "frame_contact_mm": frame_length,
        })

    rooms = []
    for room in compartments:
        for piece in room.faces:
            original = piece.face
            face, _, _ = match_face(faces, original, piece.id, tolerance)
            if len(inner_wires(face)) != len(inner_wires(original)):
                raise RuntimeError(f"{room.id} 回读后的面孔洞数量变化。")
        rooms.append({"id": room.id, "faces": len(room.faces), "stiffener_segments": len(room.lines)})

    samples = []
    for item in reference_faces:
        original = topods.Face(item.shape)
        face, area, _ = match_face(faces, original, item.id, tolerance)
        if len(inner_wires(face)) != len(inner_wires(original)):
            raise RuntimeError(f"IGS 回读后 {item.id} 的带面边界变化。")
        samples.append({"id": item.id, "area_mm2": area})

    # Edges embedded in a plate boundary do not count as independently exported lines.
    explorer = TopExp_Explorer(shape, TopAbs_EDGE, TopAbs_FACE)
    signatures = []
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        signatures.append((edge_endpoints(edge), edge_length(edge), edge))
        explorer.Next()
    if len(signatures) != edge_count:
        raise RuntimeError("IGS 回读后独立线段数量变化。")
    expected_edges = [(line.id, line.edge, False) for line in lines]
    expected_edges.extend((item.id, topods.Edge(item.shape), True) for item in reference_edges)
    for component_id, original, check_curve in expected_edges:
        expected, expected_length = edge_endpoints(original), edge_length(original)
        for index, (pair, length, imported) in enumerate(signatures):
            if abs(length - expected_length) > tolerance:
                continue
            # IGES rounding can change the sort order of endpoints with equal X or Y.
            if (any(all(dist(actual, target) <= tolerance for actual, target in zip(ordered, expected))
                    for ordered in (pair, reversed(pair)))
                    and (not check_curve or contour_samples_match(original, imported, tolerance))):
                signatures.pop(index)
                break
        else:
            raise RuntimeError(f"IGS 回读后找不到与 {component_id} 一致的曲线。")
    report = {"roots": root_count, "faces": face_count, "standalone_edges": edge_count,
              "decks": plates, "transverse_frames": frames, "longitudinal_beam_webs": beams,
              "compartments": rooms}
    if reference_components:
        report["hull_inward_reference"] = {"contour_segments": len(reference_edges), "sample_faces": samples}
    return report


def export_preview(builds: tuple[DeckBuild, ...], run_dir: Path, tolerance: float,
                   frame_sides: tuple[FrameSide, ...] = (), beam_webs: tuple[BeamWeb, ...] = (),
                   compartments: tuple[CompartmentBuild, ...] = (),
                   components: tuple[Component, ...] | None = None,
                   *, reference_components: tuple[Component, ...] = ()) -> dict:
    registry = components if components is not None else collect_components(
        builds, frame_sides, beam_webs, compartments, reference_components,
    )
    parts = [component.shape for component in registry]
    # Direct child order in this BREP defines each geometry_index in the manifest.
    if not breptools.Write(compound(parts), str(run_dir / "geometry.brep")):
        raise RuntimeError("构件 BREP 几何写入失败。")
    pending = run_dir / "preview.pending.igs"
    # Separate roots let FreeCAD's document importer create visible objects.
    writer = IGESControl_Writer("MM", 0)
    for part in parts:
        if not writer.AddShape(part):
            raise RuntimeError("IGS 写出器无法接受预览构件。")
    if not writer.Write(str(pending)):
        raise RuntimeError("预览 IGS 写入失败。")
    report = verify_preview(pending, builds, tolerance, frame_sides, beam_webs, compartments,
                            reference_components=reference_components)
    pending.replace(run_dir / "preview.igs")
    return report


def _review_label(index: int) -> str:
    return f"R{index:07d}"


def _review_face_boundary_match(original, imported, area_difference, tolerance) -> bool:
    original_edges = [topods.Edge(edge) for edge in explore(original, TopAbs_EDGE)]
    imported_edges = [topods.Edge(edge) for edge in explore(imported, TopAbs_EDGE)]
    # A boundary displaced by at most the length tolerance can change the
    # integrated area by approximately perimeter times that tolerance.
    perimeter = sum(edge_length(edge) for edge in original_edges)
    if not original_edges or not imported_edges or area_difference > perimeter * tolerance:
        return False
    for source, target in ((original_edges, imported_edges), (imported_edges, original_edges)):
        boundary = compound(target)
        for edge in source:
            curve = BRepAdaptor_Curve(edge)
            start, end = curve.FirstParameter(), curve.LastParameter()
            for index in range(17):
                point = curve.Value(start + (end - start) * index / 16)
                gap = BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(point).Vertex(), boundary)
                if not gap.IsDone() or gap.Value() > tolerance:
                    return False
    return True


_READBACK_SHAPE_TYPES = {
    TopAbs_COMPOUND: "compound", TopAbs_COMPSOLID: "compsolid", TopAbs_SOLID: "solid",
    TopAbs_SHELL: "shell", TopAbs_FACE: "face", TopAbs_WIRE: "wire",
    TopAbs_EDGE: "edge", TopAbs_VERTEX: "vertex",
}


def _describe_review_shape(shape, shape_type, valid=None) -> dict:
    description = {"shape_type": _READBACK_SHAPE_TYPES.get(shape_type), "valid": valid}
    try:
        if shape_type is not None and valid is None:
            description["valid"] = bool(BRepCheck_Analyzer(shape).IsValid())
        if shape_type == TopAbs_EDGE:
            length = float(edge_length(topods.Edge(shape)))
            if isfinite(length):
                description["length_mm"] = length
    except (RuntimeError, ValueError) as error:
        description["diagnostic_error"] = str(error)
    return description


def _check_review_geometry(part: Component, actual, tolerance: float) -> bool:
    """Check one valid shape and report whether a face needed contour matching."""
    if actual.ShapeType() == TopAbs_FACE:
        original = topods.Face(part.shape)
        imported = topods.Face(actual)
        expected_area, expected_center = face_properties(original)
        area, center = face_properties(imported)
        if dist(center, expected_center) > tolerance:
            raise RuntimeError(f"看模 IGS 回读后 {part.id} 的面位置变化。")
        checked_boundary = not isclose(area, expected_area, rel_tol=1e-8)
        if checked_boundary and not _review_face_boundary_match(original, imported, abs(area - expected_area), tolerance):
            raise RuntimeError(f"看模 IGS 回读后 {part.id} 的面面积或轮廓变化。")
        expected_holes = inner_wires(original)
        actual_holes = inner_wires(imported)
        radii = circular_radii(actual_holes)
        expected_radii = circular_radii(expected_holes)
        if (len(actual_holes) != len(expected_holes) or len(radii) != len(expected_radii)
                or any(abs(a - b) > tolerance for a, b in zip(radii, expected_radii))):
            raise RuntimeError(f"看模 IGS 回读后 {part.id} 的孔洞变化。")
        return checked_boundary

    original = topods.Edge(part.shape)
    imported = topods.Edge(actual)
    endpoints = edge_endpoints(imported)
    expected = edge_endpoints(original)
    if (abs(edge_length(imported) - edge_length(original)) > tolerance
            or not any(all(dist(a, b) <= tolerance for a, b in zip(pair, expected))
                       for pair in (endpoints, reversed(endpoints)))
            or not contour_samples_match(original, imported, tolerance)):
        raise RuntimeError(f"看模 IGS 回读后 {part.id} 的曲线位置或长度变化。")
    return False


def _verify_review_roots(path: Path, registry: tuple[Component, ...], tolerance: float, *,
                         allow_partial: bool = False) -> dict:
    reader = IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError("无法回读看模 IGS。")
    warnings = []

    def warn_or_raise(error: Exception, reason: str, **context):
        if not allow_partial:
            raise error
        warnings.append({"reason": reason, "message": str(error), **context})

    root_count = reader.NbRootsForTransfer()
    if root_count != len(registry):
        warn_or_raise(RuntimeError(f"看模 IGS 独立根实体数量发生变化：{root_count} / {len(registry)}。"),
                      "root_count_mismatch", roots=root_count, expected_roots=len(registry))

    expected = {_review_label(index): part for index, part in enumerate(registry)}
    remaining = expected.copy()
    faces = edges = usable = 0
    boundary_verified_faces = []
    for index in range(1, root_count + 1):
        entity = IGESData_IGESEntity.DownCast(reader.RootForTransfer(index))
        label = entity.ShortLabel().ToCString().strip() if entity is not None and entity.HasShortLabel() else ""
        name = entity.NameValue().ToCString().strip() if entity is not None and entity.HasName() else ""
        if label not in remaining or name != label:
            part = expected.get(label)
            warn_or_raise(RuntimeError(f"看模 IGS 根实体标签缺失、重复或与短标签不同：{label!r} / {name!r}。"),
                          "root_label_mismatch", root_index=index, root_label=label, root_name=name,
                          component_id=part.id if part else None, kind=part.kind if part else None)
            continue
        part = remaining.pop(label)
        context = {"root_index": index, "root_label": label, "component_id": part.id, "kind": part.kind}
        previous_count = reader.NbShapes()
        try:
            if not reader.TransferOneRoot(index) or reader.NbShapes() != previous_count + 1:
                raise RuntimeError(f"看模 IGS 无法单独回读 {part.id}。")
            actual = reader.Shape(reader.NbShapes())
        except (RuntimeError, ValueError) as error:
            warn_or_raise(error, "root_transfer_failed", **context)
            continue
        actual_type = None if actual.IsNull() else actual.ShapeType()
        original_type = part.shape.ShapeType()
        actual_valid = None
        failure_reason = "shape_check_failed"
        try:
            if actual_type is not None and (allow_partial or actual_type == original_type):
                actual_valid = bool(BRepCheck_Analyzer(actual).IsValid())
                if actual_valid and (actual_type == TopAbs_EDGE or TopExp_Explorer(actual, TopAbs_EDGE).More()):
                    usable += 1
            if actual_type != original_type or not actual_valid:
                failure_reason = ("null_shape" if actual_type is None else
                                  "shape_type_changed" if actual_type != original_type else "invalid_shape")
                raise RuntimeError(f"看模 IGS 的 {part.id} 回读形状无效或类型变化。")
            failure_reason = "geometry_changed"
            checked_boundary = _check_review_geometry(part, actual, tolerance)
        except (RuntimeError, ValueError) as error:
            if not allow_partial:
                raise
            warn_or_raise(error, failure_reason, **context,
                          original=_describe_review_shape(part.shape, original_type),
                          readback=_describe_review_shape(actual, actual_type, actual_valid))
            continue
        if actual_type == TopAbs_FACE:
            if checked_boundary:
                boundary_verified_faces.append(part.id)
            faces += 1
        else:
            edges += 1

    for label, part in remaining.items():
        warn_or_raise(RuntimeError(f"看模 IGS 回读未找到构件 {part.id}。"), "missing_root",
                      root_label=label, component_id=part.id, kind=part.kind)
    if not usable:
        raise RuntimeError("看模 IGS 无可用的已匹配几何。")
    return {"status": "warnings" if warnings else "passed", "warnings": warnings,
            "roots": root_count, "expected_roots": len(registry), "usable_mapped_roots": usable,
            "faces": faces, "standalone_edges": edges, "boundary_verified_faces": boundary_verified_faces}


def export_review_iges(registry: tuple[Component, ...], run_dir: Path, tolerance: float,
                       output_name: str = "engine_room_overview.igs", *, allow_partial: bool = False) -> dict:
    """Write named roots and optionally keep a readable preview with readback warnings."""
    registry = tuple(registry)
    if not registry or len(registry) > 10_000_000:
        raise ValueError("看模 IGS 的构件数量超出短标签范围。")
    if not all(part.shape.ShapeType() in (TopAbs_FACE, TopAbs_EDGE) for part in registry):
        raise ValueError("看模 IGS 只接受独立的面或线。")
    if Path(output_name).name != output_name or Path(output_name).suffix.lower() not in (".igs", ".iges"):
        raise ValueError("看模 IGS 输出名必须是 .igs 或 .iges 文件名。")
    writer = IGESControl_Writer("MM", 0)
    for index, part in enumerate(registry):
        if not writer.AddShape(part.shape):
            raise RuntimeError(f"看模 IGS 无法写入 {part.id}。")
        result = transferbrep.TransientFromShape(writer.TransferProcess(), part.shape)
        entity = IGESData_IGESEntity.DownCast(result)
        if entity is None or writer.Model().Number(entity) <= 0:
            raise RuntimeError(f"看模 IGS 无法定位 {part.id} 对应的根实体。")
        # The IGES reader uses the directory short label as NameValue when no long name exists.
        entity.SetLabel(TCollection_HAsciiString(_review_label(index)), -1)

    destination = run_dir / output_name
    pending = destination.with_name(f"{destination.stem}.pending{destination.suffix}")
    try:
        writer.ComputeModel()
        if not writer.Write(str(pending)):
            raise RuntimeError("看模 IGS 写入失败。")
        report = _verify_review_roots(pending, registry, tolerance, allow_partial=allow_partial)
        pending.replace(destination)
    finally:
        pending.unlink(missing_ok=True)
    return {"file": output_name, **report, "naming": "R + 7-digit zero-based geometry_index"}
