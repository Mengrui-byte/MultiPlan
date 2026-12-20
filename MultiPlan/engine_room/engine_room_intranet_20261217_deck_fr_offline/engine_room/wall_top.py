"""Fit the tops of vertical walls to a deck defined by a transverse YZ profile."""

from dataclasses import replace

from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCC.Core.gp import gp_Pnt

from jicang.apply_openings import boolean_result
from jicang.hull_plane_facesV2 import HullPlaneError, face_area
from jicang.platform_compartment_linesV2 import edge_length, unique_subshapes

from .geometry import compound


def upper_profile(overview, wall):
    if wall.upper_panel_id == getattr(overview, "upper_panel_id", None):
        return overview.upper_profile_yz_mm
    return ()


def top_z(profile, y, tolerance):
    for (y0, z0), (y1, z1) in zip(profile, profile[1:]):
        if y0 - tolerance <= y <= y1 + tolerance:
            return z0 + (z1-z0)*(max(y0, min(y1, y))-y0)/(y1-y0)
    raise HullPlaneError(f"Y={y:g} mm 超出上甲板梁拱剖面。")


def _on_top(edge, profile, tolerance):
    curve = BRepAdaptor_Curve(edge)
    low, high = curve.FirstParameter(), curve.LastParameter()
    for parameter in (low, .5*(low+high), high):
        point = curve.Value(parameter)
        if not profile[0][0]-tolerance <= point.Y() <= profile[-1][0]+tolerance:
            return False
        if abs(point.Z()-top_z(profile, point.Y(), tolerance)) > tolerance:
            return False
    return True


def _overlap(edge, surface, tolerance, label):
    shared = boolean_result(BRepAlgoAPI_Common(), edge, surface, tolerance, label)
    return sum(edge_length(e) for e in unique_subshapes(shared, TopAbs_EDGE))


def camber_wall(result, x, lower_z, profile, tolerance, hull_contact=None):
    """Trim the already verified hull section, retaining its real curved sides."""
    label = f"X={x:g} mm 梁拱横舱壁"
    base = lower_z - max(1., 100*tolerance)
    poly = BRepBuilderAPI_MakePolygon()
    for y, z in ((profile[0][0], base), *profile, (profile[-1][0], base)):
        poly.Add(gp_Pnt(x, y, z))
    poly.Close()
    mask = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    trimmed = boolean_result(BRepAlgoAPI_Common(), result.face, mask, tolerance, label)
    faces = unique_subshapes(trimmed, TopAbs_FACE)
    if len(faces) != 1 or not BRepCheck_Analyzer(faces[0]).IsValid():
        raise HullPlaneError(f"{label} 上沿裁剪后未得到单个有效壁面。")
    face = faces[0]
    top, rest = [], []
    for edge in unique_subshapes(face, TopAbs_EDGE):
        (top if _on_top(edge, profile, tolerance) else rest).append(edge)
    if not top or not rest:
        raise HullPlaneError(f"{label} 的梁拱上缘或船壳边界缺失。")
    if hull_contact is not None:
        # A clip may shorten side edges, but must not introduce an
        # artificial vertical boundary at the ends of the camber profile.
        prior = compound(unique_subshapes(result.face, TopAbs_EDGE))
        actual = [edge_length(e) for e in rest]
        covered = [_overlap(e, prior, tolerance, label) for e in rest]
        lost = sum(abs(a-b) for a,b in zip(actual, covered))
        if lost > tolerance:
            raise HullPlaneError(f"{label} 裁剪后侧缘或底缘脱离船壳 {lost:g} mm。")
        hull_contact.update(boundary_mm=sum(actual), contact_mm=sum(covered),
                            unmatched_mm=lost, boundary_edges=len(rest))
    area = face_area(face)
    diag = replace(result.diagnostics, selected_area=area,
                   selected_area_ratio=area/result.diagnostics.rectangle_area)
    return replace(result, face=face, area=area, diagnostics=diag), top


def camber_contact(edges, supports, wall, profile, tolerance, original=None):
    """Sum actual top-edge lengths along each slope, never projected widths."""
    lengths = {}
    for deck, face in supports:
        if original:
            face = original.get(deck.panel_id, face)
        lengths[deck.panel_id] = sum(_overlap(e, face, tolerance, wall.station_id) for e in edges)
    boundary = sum(edge_length(e) for e in edges)
    contact = sum(lengths.values())
    return dict(status="full_contact" if abs(boundary-contact) <= tolerance else "needs_review",
                panel_id=wall.upper_panel_id, z_mm=max(z for _, z in profile),
                profile_yz_mm=profile, boundary_mm=boundary, contact_mm=contact,
                unmatched_mm=abs(boundary-contact), piece_contact_mm=lengths)
