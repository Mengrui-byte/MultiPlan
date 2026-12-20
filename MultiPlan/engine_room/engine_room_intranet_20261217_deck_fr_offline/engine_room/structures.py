"""Build hull-clipped double-bottom panels and transverse bulkheads."""

from dataclasses import replace
from math import atan2, isfinite

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing, BRepBuilderAPI_Transform
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopoDS import topods
from OCC.Core.gp import gp_Ax1, gp_Dir, gp_Pln, gp_Pnt, gp_Trsf

from jicang.hull_plane_facesV2 import HullPlaneError, SliceResult, build_hull_faces
from jicang.platform_compartment_linesV2 import edge_length, unique_subshapes


def build_bottom_segment(hull, x_bounds, y_bounds, z_start, z_end, tolerance) -> SliceResult:
    """Intersect a ruled panel with the hull at the exact segment endpoints."""
    x_start, x_end = x_bounds
    if not all(isfinite(value) for value in (x_start, x_end, z_start, z_end, tolerance)):
        raise HullPlaneError("Double-bottom segment coordinates and tolerance must be finite.")
    if tolerance <= 0 or x_end - x_start <= 10 * tolerance:
        raise HullPlaneError("Double-bottom segment requires a positive tolerance and X span.")

    # Rotate around the first endpoint so the existing horizontal cutter works
    # at constant Z. A rigid transform preserves curves, lengths and areas.
    rotation = gp_Trsf()
    rotation.SetRotation(
        gp_Ax1(gp_Pnt(x_start, 0.0, z_start), gp_Dir(0.0, 1.0, 0.0)),
        atan2(z_end - z_start, x_end - x_start),
    )
    flat_x_end = gp_Pnt(x_end, 0.0, z_end).Transformed(rotation).X()
    flat_hull = BRepBuilderAPI_Transform(hull, rotation, False).Shape()
    result = build_hull_faces(
        flat_hull, "z", [((x_start + flat_x_end) / 2, 0.0, z_start)],
        {"x": (x_start, flat_x_end), "y": y_bounds},
        tolerance=tolerance, method="split",
    )[0]
    if z_start == z_end:
        return result
    inverse = rotation.Inverted()
    face = topods.Face(BRepBuilderAPI_Transform(result.face, inverse, False).Shape())
    if not BRepCheck_Analyzer(face).IsValid():
        raise HullPlaneError("Double-bottom face is invalid in hull coordinates.")
    center = gp_Pnt(*result.center).Transformed(inverse)
    return replace(result, center=(center.X(), center.Y(), center.Z()), face=face)


def build_watertight_bulkhead(hull, x, y_bounds, z_bounds, tolerance) -> SliceResult:
    """Build a transverse bulkhead at the exact X coordinate."""
    lower_z, upper_z = z_bounds
    centers = [(x, 0.0, (lower_z + upper_z) / 2)]
    bounds = {"y": y_bounds, "z": z_bounds}
    try:
        return build_hull_faces(
            hull, "x", centers, bounds, tolerance=tolerance, method="split",
        )[0]
    except HullPlaneError as original_error:
        # IGES imports separate adjacent hull faces, so a cut exactly at a
        # panel seam can need shared topology. Keep the requested X fixed.
        sewing = BRepBuilderAPI_Sewing(tolerance)
        sewing.Add(hull)
        sewing.Perform()
        try:
            result = build_hull_faces(
                sewing.SewedShape(), "x", centers, bounds, tolerance=tolerance, method="split",
            )[0]
        except HullPlaneError as sewn_error:
            raise sewn_error from original_error
        diagnostics = replace(result.diagnostics, effective_method="sewn_shell_split")
        return replace(result, method="sewn_shell_split", diagnostics=diagnostics)


def _z_bounds(shape):
    box = Bnd_Box()
    brepbndlib.AddOptimal(shape, box, False, False)
    box.SetGap(0.0)
    _, _, low, _, _, high = box.Get()
    return low, high


def build_hull_closed_bulkhead(hull, x, y_bounds, upper_z, tolerance):
    """Close a transverse face from the local hull section to its upper panel."""
    plane = gp_Pln(gp_Pnt(x, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0))
    section = BRepAlgoAPI_Section(hull, plane, False)
    section.SetFuzzyValue(tolerance)
    section.SetNonDestructive(True)
    section.Approximation(True)
    section.Build()
    if (not section.IsDone() or section.HasErrors() or section.Shape().IsNull()
            or not unique_subshapes(section.Shape(), TopAbs_EDGE)):
        raise HullPlaneError(f"X={x:g} mm 无法提取原始船壳横截线。")
    hull_section = section.Shape()
    bottom_z, _ = _z_bounds(hull_section)
    if upper_z - bottom_z <= 10 * tolerance:
        raise HullPlaneError(f"X={x:g} mm 的上边界与船壳底部没有足够高差。")

    # The carrier extends below the actual hull toe so the shell determines
    # the lower boundary. No synthetic horizontal lower edge is retained.
    carrier_floor = bottom_z - 100 * tolerance
    result = build_watertight_bulkhead(hull, x, y_bounds, (carrier_floor, upper_z), tolerance)
    actual_bottom_z, _ = _z_bounds(result.face)
    if abs(actual_bottom_z - bottom_z) > tolerance:
        raise HullPlaneError(f"X={x:g} mm 的舱壁未落到原始船壳最低点。")

    lengths, overlaps = [], []
    for edge in unique_subshapes(result.face, TopAbs_EDGE):
        if all(abs(z - upper_z) <= tolerance for z in _z_bounds(edge)):
            continue
        common = BRepAlgoAPI_Common(edge, hull_section)
        common.SetFuzzyValue(tolerance)
        common.SetNonDestructive(True)
        common.Build()
        if not common.IsDone() or common.HasErrors() or common.Shape().IsNull():
            raise HullPlaneError(f"X={x:g} mm 无法核对舱壁边缘与原始船壳的接合。")
        length = edge_length(edge)
        overlap = sum(edge_length(item) for item in unique_subshapes(common.Shape(), TopAbs_EDGE))
        lengths.append(length)
        overlaps.append(overlap)
    unmatched = sum(abs(length - overlap) for length, overlap in zip(lengths, overlaps))
    if not lengths or sum(lengths) <= tolerance or unmatched > tolerance:
        raise HullPlaneError(f"X={x:g} mm 的舱壁侧缘或底缘未完整贴合船壳截线。")
    return result, {
        "status": "full_contact", "basis": "raw_hull_transverse_section", "bottom_z_mm": bottom_z,
        "boundary_mm": sum(lengths), "contact_mm": sum(overlaps), "unmatched_mm": unmatched,
        "boundary_edges": len(lengths),
    }
