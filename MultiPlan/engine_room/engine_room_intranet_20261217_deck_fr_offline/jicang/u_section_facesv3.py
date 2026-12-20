"""Create planar U-section strip faces from IGES, using pythonocc-core.

Example:
    python u_section_facesv3.py H2873_shape.igs --x 38100 --offset 2000 --out faces --tol 1e-2

Python 调用：
    results = generate_section_faces(
        "shape.igs", [100, 200, 300], offset=20, output_dir="faces",
        tolerance=1e-3, combined_igs="all_faces.igs",
    )

处理规则：用 X=x 平面求截线，沿截面内侧法线偏移 offset，连接同侧新旧端点，
闭合建面。每个 x 输出一个 IGES，可另存包含全部面的 combined_igs。默认回读
输出文件并核对面数、有效性和面积。

截线必须是一条无分叉、穿过 Y=0 的开放 U 形曲线。偏移后断开、自交、重叠
或距离不足时报告错误。tolerance 应远小于 offset 和要保留的最小几何特征。

The cutting planes are X=x (normal parallel to X). All distances are in the
imported OCC model's units, normally mm. The original section curves are
retained. Offset curves are represented by splines within geometric tolerance
for face construction and IGES export.
"""

from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, List, Optional, Sequence, Tuple

try:
    from OCC.Core.BRep import BRep_Builder, BRep_Tool
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCC.Core.BRepBuilderAPI import (
        BRepBuilderAPI_MakeEdge,
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeVertex,
        BRepBuilderAPI_MakeWire,
    )
    from OCC.Core.BRepCheck import BRepCheck_Analyzer
    from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
    from OCC.Core.GC import GC_MakeArcOfCircle
    from OCC.Core.Geom import Geom_OffsetCurve, Geom_Plane, Geom_TrimmedCurve
    from OCC.Core.GeomAbs import GeomAbs_C1
    from OCC.Core.GeomConvert import GeomConvert_ApproxCurve
    from OCC.Core.Geom2d import Geom2d_TrimmedCurve
    from OCC.Core.Geom2dAPI import Geom2dAPI_InterCurveCurve
    from OCC.Core.GeomAPI import GeomAPI_IntCS
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.IFSelect import IFSelect_RetDone
    from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
    from OCC.Core.ShapeFix import ShapeFix_Face
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import TopoDS_Compound
    from OCC.Core.gp import gp_Ax3, gp_Dir, gp_Pln, gp_Pnt, gp_Vec

    try:
        from OCC.Core.TopoDS import topods
        _as_edge = topods.Edge
        _as_face = topods.Face
    except ImportError:
        from OCC.Core.TopoDS import topods_Edge as _as_edge
        from OCC.Core.TopoDS import topods_Face as _as_face
    try:
        from OCC.Core.GeomAPI import geomapi
        _to_2d = geomapi.To2d
    except ImportError:
        from OCC.Core.GeomAPI import geomapi_To2d as _to_2d
    try:
        from OCC.Core.BRepGProp import brepgprop
        _surface_properties = brepgprop.SurfaceProperties
    except ImportError:
        from OCC.Core.BRepGProp import brepgprop_SurfaceProperties as _surface_properties
    OCC_IMPORT_ERROR = None
except ImportError as exc:
    OCC_IMPORT_ERROR = exc


Point = Tuple[float, float, float]


class SectionError(RuntimeError):
    """The input does not define one unambiguous, valid U-section face."""


@dataclass(frozen=True)
class SectionResult:
    x: float
    face: Any
    outer_wire: Any
    inner_wire: Any
    join_point: Point
    area: float
    output_path: Optional[str] = None


@dataclass(frozen=True)
class _Piece:
    """A directed parameter interval on an original OCC curve."""

    curve: Any
    u0: float
    u1: float

    def start(self):
        return self.curve.Value(self.u0)

    def end(self):
        return self.curve.Value(self.u1)

    def reversed(self):
        return _Piece(self.curve, self.u1, self.u0)

    def trimmed(self):
        return Geom_TrimmedCurve(
            self.curve, min(self.u0, self.u1), max(self.u0, self.u1), True, False
        )


@dataclass(frozen=True)
class _Hit:
    index: int
    parameter: float
    point: Any
    position: float  # edge index + directed fraction, used only for ordering


def require_occ():
    if OCC_IMPORT_ERROR is not None:
        raise SectionError(
            "pythonocc-core is unavailable. Run in an OCC Conda environment, "
            "or install with: conda install -c conda-forge pythonocc-core"
        ) from OCC_IMPORT_ERROR


def _settings(x, offset, tolerance):
    if not all(math.isfinite(float(v)) for v in (x, offset, tolerance)):
        raise SectionError("x, offset and tolerance must be finite numbers.")
    if tolerance <= 0:
        raise SectionError("tolerance must be positive.")
    if offset <= 2 * tolerance:
        raise SectionError("offset must exceed 2 * tolerance.")


def _xyz(point):
    return (point.X(), point.Y(), point.Z())


def _shapes(shape, kind):
    explorer = TopExp_Explorer(shape, kind)
    result = []
    while explorer.More():
        current = explorer.Current()
        if not any(current.IsSame(previous) for previous in result):
            result.append(current)
        explorer.Next()
    return result


def read_iges(path):
    """Read all IGES roots, applying the reader's normal unit conversion."""
    require_occ()
    path = os.fspath(path)
    if not os.path.isfile(path):
        raise SectionError("Input IGES does not exist: {}".format(path))
    reader = IGESControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise SectionError("Cannot read IGES: {}".format(path))
    if reader.TransferRoots() == 0:
        raise SectionError("IGES has no transferable roots: {}".format(path))
    shape = reader.OneShape()
    if shape.IsNull():
        raise SectionError("IGES produced a null shape: {}".format(path))
    return shape


def face_area(face):
    require_occ()
    properties = GProp_GProps()
    # Section curves may be non-uniform BSplines. The default fixed-order
    # integration can give materially wrong areas even on a planar face.
    _surface_properties(face, properties, 1e-9)
    return abs(properties.Mass())


def _order_edges(edges, tolerance):
    """Order a single open chain, including independently imported vertices."""
    unique = []
    for edge in edges:
        edge = _as_edge(edge)
        if not any(edge.IsSame(other) for other in unique):
            unique.append(edge)
    pieces = []
    for edge in unique:
        if BRep_Tool.Degenerated(edge):
            continue
        # This overload returns the world-space curve, including Location.
        curve, first, last = BRep_Tool.Curve(edge)
        if curve is None or not all(math.isfinite(u) for u in (first, last)):
            raise SectionError("Section contains a missing or unbounded 3D curve.")
        if first == last:
            raise SectionError("Section contains a zero parameter interval.")
        pieces.append(_Piece(curve, first, last))
    if not pieces:
        raise SectionError("No section edges were found.")

    points = [point for piece in pieces for point in (piece.start(), piece.end())]
    parent = list(range(len(points)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, point in enumerate(points):
        for j in range(i):
            if point.Distance(points[j]) <= tolerance:
                parent[root(i)] = root(j)
    groups = {}
    for i in range(len(points)):
        groups.setdefault(root(i), []).append(i)
    # Do not let transitive tolerance clustering heal an arbitrarily large gap.
    for members in groups.values():
        if any(points[i].Distance(points[j]) > tolerance
               for i in members for j in members):
            raise SectionError("Ambiguous endpoint cluster exceeds tolerance.")
    nodes = [root(i) for i in range(len(points))]
    incident = {node: [] for node in groups}
    for i in range(len(pieces)):
        a, b = nodes[2 * i:2 * i + 2]
        if a == b:
            raise SectionError("Closed or sub-tolerance section edge encountered.")
        incident[a].append(i)
        incident[b].append(i)
    endpoints = [node for node, links in incident.items() if len(links) == 1]
    if len(endpoints) != 2 or any(len(links) > 2 for links in incident.values()):
        raise SectionError(
            "Expected one open, unbranched U-section with two endpoints; "
            "found {} endpoints (possible gaps, branches, or a closed section)."
            .format(len(endpoints))
        )
    start = min(endpoints, key=lambda node: points[node].Y())
    end = next(node for node in endpoints if node != start)
    if points[start].Y() >= -tolerance or points[end].Y() <= tolerance:
        raise SectionError("The open endpoints must lie on opposite sides of Y=0.")
    ordered, used, node = [], set(), start
    while True:
        available = [i for i in incident[node] if i not in used]
        if not available:
            break
        i = available[0]
        used.add(i)
        a, b = nodes[2 * i:2 * i + 2]
        ordered.append(pieces[i] if a == node else pieces[i].reversed())
        node = b if a == node else a
    if len(used) != len(pieces):
        raise SectionError("The section has multiple disconnected components.")
    return ordered


def _y_hits(pieces, y_value, tolerance):
    """Intersect finite curves with Y=constant, including endpoint hits."""
    plane = Geom_Plane(gp_Pln(gp_Pnt(0, y_value, 0), gp_Dir(0, 1, 0)))
    hits = []
    for i, piece in enumerate(pieces):
        intersection = GeomAPI_IntCS(piece.trimmed(), plane)
        if not intersection.IsDone():
            raise SectionError("Curve/plane intersection failed at Y={}.".format(y_value))
        if intersection.NbSegments():
            raise SectionError(
                "A section segment lies in Y={}; the cut is not unique.".format(y_value)
            )
        params = [
            intersection.Parameters(j)[2]
            for j in range(1, intersection.NbPoints() + 1)
        ]
        params.extend(u for u in (piece.u0, piece.u1)
                      if abs(piece.curve.Value(u).Y() - y_value) <= tolerance)
        lo, hi = sorted((piece.u0, piece.u1))
        for u in params:
            if not lo <= u <= hi:
                continue
            p = piece.curve.Value(u)
            # Prefer a nearby existing endpoint over creating a tiny sliver.
            for endpoint_u in (piece.u0, piece.u1):
                if p.Distance(piece.curve.Value(endpoint_u)) <= tolerance:
                    u = endpoint_u
                    p = piece.curve.Value(u)
                    break
            position = i + (u - piece.u0) / (piece.u1 - piece.u0)
            hit = _Hit(i, u, p, position)
            if not any(
                abs(hit.position - old.position) <= 1e-10
                and p.Distance(old.point) <= tolerance for old in hits
            ):
                hits.append(hit)
    return sorted(hits, key=lambda hit: hit.position)


def _plane(x):
    # In this plane's parameter system, U=world Y and V=world Z.
    return gp_Pln(gp_Ax3(gp_Pnt(x, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)))


def _curves_2d(pieces, plane):
    result = []
    for piece in pieces:
        curve = piece.curve
        while isinstance(curve, Geom_TrimmedCurve):
            curve = curve.BasisCurve()
        curve2d = _to_2d(curve, plane)
        result.append(Geom2d_TrimmedCurve(
            curve2d, min(piece.u0, piece.u1), max(piece.u0, piece.u1), True, False
        ))
    return result


def _check_simple_boundary(pieces, plane, tolerance, closed):
    """Reject crossings/overlaps, including self intersections within one edge."""
    curves = _curves_2d(pieces, plane)
    for i, curve in enumerate(curves):
        intersection = Geom2dAPI_InterCurveCurve(curve, tolerance)
        if not intersection.Intersector().IsDone():
            raise SectionError("Curve self-intersection check failed.")
        if intersection.NbPoints() or intersection.NbSegments():
            raise SectionError("A boundary edge intersects or overlaps itself.")
        for j in range(i):
            intersection = Geom2dAPI_InterCurveCurve(curves[j], curve, tolerance)
            if not intersection.Intersector().IsDone():
                raise SectionError("Boundary intersection check failed.")
            if intersection.NbSegments():
                raise SectionError("Boundary edges overlap; no simple strip face exists.")
            allowed = []
            if i == j + 1:
                allowed.append(pieces[j].end())
            if closed and j == 0 and i == len(pieces) - 1:
                allowed.append(pieces[0].start())
            for k in range(1, intersection.NbPoints() + 1):
                point = intersection.Point(k)
                if not any(math.hypot(point.X() - p.Y(), point.Y() - p.Z())
                           <= tolerance for p in allowed):
                    raise SectionError(
                        "Boundary self-intersection detected between edges {} and {}."
                        .format(j, i)
                    )


def _make_wire(pieces, tolerance, closed=False):
    """Build exact edges using shared, tolerance-bounded junction vertices."""
    if not pieces:
        raise SectionError("Cannot construct an empty wire.")
    junctions = [pieces[0].start()]
    for left, right in zip(pieces, pieces[1:]):
        p, q = left.end(), right.start()
        if p.Distance(q) > tolerance:
            raise SectionError("Wire has a gap larger than tolerance.")
        junctions.append(gp_Pnt(
            (p.X() + q.X()) / 2, (p.Y() + q.Y()) / 2, (p.Z() + q.Z()) / 2
        ))
    if closed:
        p, q = pieces[-1].end(), pieces[0].start()
        if p.Distance(q) > tolerance:
            raise SectionError("The boundary does not close within tolerance.")
        junctions[0] = gp_Pnt(
            (p.X() + q.X()) / 2, (p.Y() + q.Y()) / 2, (p.Z() + q.Z()) / 2
        )
    else:
        junctions.append(pieces[-1].end())
    vertices = [BRepBuilderAPI_MakeVertex(p).Vertex() for p in junctions]
    builder = BRep_Builder()
    for vertex in vertices:
        builder.UpdateVertex(vertex, tolerance)
    if closed:
        vertices.append(vertices[0])
    wire_builder = BRepBuilderAPI_MakeWire()
    for i, piece in enumerate(pieces):
        if piece.u0 < piece.u1:
            edge_builder = BRepBuilderAPI_MakeEdge(
                piece.curve, vertices[i], vertices[i + 1], piece.u0, piece.u1
            )
        else:
            edge_builder = BRepBuilderAPI_MakeEdge(
                piece.curve, vertices[i + 1], vertices[i], piece.u1, piece.u0
            )
        if not edge_builder.IsDone():
            raise SectionError("Cannot build trimmed edge {}: {}.".format(i, edge_builder.Error()))
        edge = edge_builder.Edge()
        if piece.u0 > piece.u1:
            edge.Reverse()
        wire_builder.Add(edge)
        if not wire_builder.IsDone():
            raise SectionError("Cannot connect boundary edge {}.".format(i))
    wire = wire_builder.Wire()
    if closed and not wire.Closed():
        raise SectionError("OCC did not produce a closed wire.")
    return wire


def _line_piece(start, end):
    builder = BRepBuilderAPI_MakeEdge(start, end)
    if not builder.IsDone():
        raise SectionError("Cannot construct an endpoint connector.")
    curve, first, last = BRep_Tool.Curve(builder.Edge())
    return _Piece(curve, first, last)


def _offset_inward(pieces, plane, offset, tolerance):
    """Offset an open chain ordered from negative Y to positive Y."""
    inner = []
    fit_tolerance = tolerance / 4
    for i, piece in enumerate(pieces):
        try:
            # In the YZ plane the U opening is on the left of the directed
            # chain. OCC uses tangent cross axis, so use -X for a forward edge.
            forward = piece.u0 < piece.u1
            axis = gp_Dir(-1 if forward else 1, 0, 0)
            curve = Geom_OffsetCurve(piece.trimmed(), offset, axis)
            fit = GeomConvert_ApproxCurve(curve, fit_tolerance, GeomAbs_C1, 100, 12)
        except RuntimeError as exc:
            raise SectionError("Cannot construct inward offset edge {}: {}".format(i, exc)) from exc
        if not fit.IsDone() or fit.MaxError() > fit_tolerance:
            raise SectionError("Cannot fit inward offset edge {} within tolerance.".format(i))
        spline = fit.Curve()
        candidate = _Piece(spline, spline.FirstParameter(), spline.LastParameter())
        inner.append(candidate if forward else candidate.reversed())
    joined = [inner[0]]
    for i, right in enumerate(inner[1:]):
        left = joined[-1]
        if left.end().Distance(right.start()) > tolerance:
            try:
                joined[-1], transition, right = _join_offset_corner(
                    left, right, pieces[i], pieces[i + 1], plane, offset, tolerance
                )
            except RuntimeError as exc:
                raise SectionError(
                    "Cannot join inward offset at section joint {}: {}".format(i + 1, exc)
                ) from exc
            if transition is not None:
                joined.append(transition)
        joined.append(right)
    return joined


def _join_offset_corner(left, right, source_left, source_right, plane, offset, tolerance):
    t_left = source_left.curve.DN(source_left.u1, 1).Normalized()
    t_right = source_right.curve.DN(source_right.u0, 1).Normalized()
    if source_left.u1 < source_left.u0:
        t_left.Reverse()
    if source_right.u1 < source_right.u0:
        t_right.Reverse()

    turn = t_left.Crossed(t_right).X()
    if turn > 0:
        # Inside of the turn: both offset curves enter the other's clearance
        # zone, so discard the tails beyond their intersection.
        left_2d, right_2d = _curves_2d([left, right], plane)
        hits = Geom2dAPI_InterCurveCurve(left_2d, right_2d, tolerance / 4)
        intersector = hits.Intersector()
        if not intersector.IsDone() or hits.NbSegments() or hits.NbPoints() != 1:
            raise SectionError("Expected one unambiguous intersection of the offset curves.")
        hit = intersector.Point(1)
        u, v = hit.ParamOnFirst(), hit.ParamOnSecond()
        left_fraction = (u - left.u0) / (left.u1 - left.u0)
        right_fraction = (v - right.u0) / (right.u1 - right.u0)
        endpoint_eps = 1e-12  # 无量纲，只允许端点处的极小参数越界
        snap_left = 1 < left_fraction <= 1 + endpoint_eps
        snap_right = -endpoint_eps <= right_fraction < 0

        if snap_left:
            u, left_fraction = left.u1, 1.0
        if snap_right:
            v, right_fraction = right.u0, 0.0

        if not (0 < left_fraction <= 1 and 0 <= right_fraction < 1):
            raise SectionError("Trimming would consume an offset edge.")

        if snap_left or snap_right:
            gap = left.curve.Value(u).Distance(right.curve.Value(v))
            if gap > tolerance:
                raise SectionError("The endpoint-adjusted offset join is outside tolerance.")
        return _Piece(left.curve, left.u0, u), None, _Piece(right.curve, v, right.u1)

    if turn < 0:
        # Outside of the turn: the closest point along the round join is
        # the original corner. Its angle bisector gives a point on the arc.
        a, b = source_left.end(), source_right.start()
        centre = gp_Pnt((a.X() + b.X()) / 2, (a.Y() + b.Y()) / 2, (a.Z() + b.Z()) / 2)
        axis = gp_Vec(1, 0, 0)
        bisector = axis.Crossed(t_left).Added(axis.Crossed(t_right)).Normalized()
        middle = centre.Translated(bisector.Multiplied(offset))
        arc = GC_MakeArcOfCircle(left.end(), middle, right.start())
        if not arc.IsDone():
            raise SectionError("Cannot build a round offset transition.")
        curve = arc.Value()
        return left, _Piece(curve, curve.FirstParameter(), curve.LastParameter()), right

    raise SectionError("Offset curves are disconnected at a collinear joint.")



def _check_offset_distance(outer_wire, inner_wire, offset, tolerance):
    distance = BRepExtrema_DistShapeShape()
    distance.LoadS1(outer_wire)
    distance.LoadS2(inner_wire)
    distance.SetDeflection(tolerance / 4)
    distance.Perform()
    if not distance.IsDone():
        raise SectionError("Cannot verify the distance between the section and its offset.")
    actual = distance.Value()
    if not math.isfinite(actual) or abs(actual - offset) > tolerance:
        raise SectionError(
            "Inward offset clearance is {:.12g}; expected {:.12g} within tolerance."
            .format(actual, offset)
        )


def build_face_from_edges(edges, x, offset, tolerance=1e-5):
    """Construct one strip from unordered section edges on X=x.

    This lower-level entry point also accepts imported standalone section edges.
    Positive offset follows the inward normal in the section plane.
    Disconnected, self-intersecting or too-close offsets raise SectionError.
    """
    require_occ()
    x, offset, tolerance = float(x), float(offset), float(tolerance)
    _settings(x, offset, tolerance)
    pieces = _order_edges(edges, tolerance)
    plane = _plane(x)
    # Validate world-space coordinates without changing any curve geometry.
    for piece in pieces:
        for i in range(17):
            p = piece.curve.Value(piece.u0 + (piece.u1 - piece.u0) * i / 16)
            if abs(p.X() - x) > tolerance:
                raise SectionError("An input edge does not lie in the requested X plane.")
    _check_simple_boundary(pieces, plane, tolerance, closed=False)
    centre_hits = _y_hits(pieces, 0.0, tolerance)
    if len(centre_hits) != 1:
        raise SectionError(
            "Expected exactly one original Y=0 crossing; found {}.".format(len(centre_hits))
        )
    inner = _offset_inward(pieces, plane, offset, tolerance)
    if inner[0].start().Y() >= -tolerance or inner[-1].end().Y() <= tolerance:
        raise SectionError("Offset is too large: offset endpoints must retain their Y signs.")
    inner_hits = _y_hits(inner, 0.0, tolerance)
    if len(inner_hits) != 1:
        raise SectionError("Expected exactly one Y=0 crossing on the inward offset.")
    join_z = inner_hits[0].point.Z()
    if min(inner[0].start().Z(), inner[-1].end().Z()) <= join_z + tolerance:
        raise SectionError("Both open ends must be above the offset centre point for a U-section.")
    connector_positive = _line_piece(pieces[-1].end(), inner[-1].end())
    connector_negative = _line_piece(inner[0].start(), pieces[0].start())
    boundary = (
        pieces + [connector_positive]
        + [piece.reversed() for piece in reversed(inner)] + [connector_negative]
    )
    _check_simple_boundary(boundary, plane, tolerance, closed=True)
    outer_wire = _make_wire(pieces, tolerance)
    inner_wire = _make_wire(inner, tolerance)
    _check_offset_distance(outer_wire, inner_wire, offset, tolerance)
    wire = _make_wire(boundary, tolerance, closed=True)
    face_builder = BRepBuilderAPI_MakeFace(plane, wire, True)
    if not face_builder.IsDone():
        raise SectionError("Planar face construction failed: {}.".format(face_builder.Error()))
    face = face_builder.Face()
    if not BRepCheck_Analyzer(face, True).IsValid():
        if not BRepCheck_Analyzer(face, False).IsValid():
            raise SectionError("OCC reports an invalid face topology.")
        # Repair the edge curves on the plane when the closed topology is valid.
        original_area = face_area(face)
        repair = ShapeFix_Face(face)
        repair.SetPrecision(tolerance)
        repair.SetMinTolerance(min(tolerance, 1e-7))
        repair.SetMaxTolerance(tolerance)
        repair.Perform()
        face = repair.Face()
        if (not BRepCheck_Analyzer(face, True).IsValid()
                or not math.isclose(face_area(face), original_area, rel_tol=1e-8)):
            raise SectionError("OCC reports an invalid face after bounded repair.")
    area = face_area(face)
    if not math.isfinite(area) or area <= tolerance * tolerance:
        raise SectionError("The strip face has zero or invalid area.")
    return SectionResult(
        x=x, face=face, outer_wire=outer_wire, inner_wire=inner_wire,
        join_point=(x, 0.0, join_z), area=area,
    )


def build_section_face(shape, x, offset, tolerance=1e-5):
    """Intersect shape with X=x, then construct the requested planar strip."""
    require_occ()
    x, offset, tolerance = float(x), float(offset), float(tolerance)
    _settings(x, offset, tolerance)
    if shape.IsNull():
        raise SectionError("Input shape is null.")
    section = BRepAlgoAPI_Section(shape, _plane(x), False)
    section.SetFuzzyValue(tolerance)
    section.Approximation(True)
    section.ComputePCurveOn1(False)
    section.Build()
    if not section.IsDone():
        raise SectionError("OCC section failed at X={}.".format(x))
    try:
        return build_face_from_edges(
            _shapes(section.Shape(), TopAbs_EDGE), x, offset, tolerance
        )
    except SectionError as exc:
        raise SectionError("X={}: {}".format(x, exc)) from exc


def _compound(shapes):
    result = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def write_iges(shape, path):
    """Export BREP-mode IGES so the trimming boundary is retained."""
    require_occ()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = IGESControl_Writer("MM", 1)
    if writer.AddShape(shape) is False:
        raise SectionError("IGES writer rejected the shape.")
    writer.ComputeModel()
    if not writer.Write(str(path)):
        raise SectionError("Cannot write IGES: {}".format(path))


def _verify_export(path, expected, tolerance):
    imported = read_iges(path)
    faces = [_as_face(face) for face in _shapes(imported, TopAbs_FACE)]
    if len(faces) != len(expected):
        raise SectionError(
            "IGES round-trip face count {} != {}: {}".format(len(faces), len(expected), path)
        )
    for face in faces:
        if not BRepCheck_Analyzer(face, True).IsValid():
            raise SectionError("Invalid face after IGES round trip: {}".format(path))
    expected_area = sum(result.area for result in expected)
    actual_area = sum(face_area(face) for face in faces)
    if abs(expected_area - actual_area) > max(
        expected_area * 1e-5, tolerance * math.sqrt(expected_area) * 20
    ):
        raise SectionError("IGES round-trip area changed unexpectedly: {}".format(path))


def generate_section_faces(
    input_igs,
    x_list: Iterable[float],
    offset: float,
    output_dir="u_section_faces",
    *,
    tolerance=1e-5,
    combined_igs=None,
    verify_output=True,
    overwrite=False,
) -> List[SectionResult]:
    """Create one ``section_0001_x_....igs`` per x and optionally a combined IGES.

    All sections are constructed before any export. A failed/ambiguous section
    raises SectionError with its X coordinate; it is never silently omitted.
    Output files are not overwritten unless overwrite=True.
    """
    xs = [float(x) for x in x_list]
    if not xs:
        raise SectionError("x_list must not be empty.")
    offset, tolerance = float(offset), float(tolerance)
    for x in xs:
        _settings(x, offset, tolerance)
    input_path = Path(input_igs).resolve()
    paths = [
        Path(output_dir).resolve() / "section_{:04d}_x_{:.12g}.igs".format(i, x)
        for i, x in enumerate(xs, 1)
    ]
    combined_path = Path(combined_igs).resolve() if combined_igs is not None else None
    destinations = paths + ([combined_path] if combined_path is not None else [])
    normalised = [os.path.normcase(str(path)) for path in destinations]
    if len(set(normalised)) != len(normalised):
        raise SectionError("Individual and combined output paths must be distinct.")
    for path in destinations:
        if path == input_path:
            raise SectionError("Output must not overwrite the input IGES.")
        if path.exists() and not overwrite:
            raise SectionError("Output already exists (set overwrite=True): {}".format(path))
    shape = read_iges(input_path)
    results = [build_section_face(shape, x, offset, tolerance) for x in xs]
    exported = []
    for result, path in zip(results, paths):
        write_iges(result.face, path)
        if verify_output:
            _verify_export(path, [result], tolerance)
        exported.append(SectionResult(
            result.x, result.face, result.outer_wire, result.inner_wire,
            result.join_point, result.area, str(path),
        ))
    if combined_path is not None:
        write_iges(_compound(result.face for result in results), combined_path)
        if verify_output:
            _verify_export(combined_path, results, tolerance)
    return exported


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Cut X=constant U-sections, offset inward, and export strip faces."
    )
    parser.add_argument("input_igs", help="Input shape.igs / shape.iges")
    parser.add_argument("--x", nargs="+", required=True, type=float, dest="x_list")
    parser.add_argument("--offset", required=True, type=float)
    parser.add_argument("--out", default="u_section_faces", help="Individual IGES output directory")
    parser.add_argument("--tol", default=1e-5, type=float, help="Geometric tolerance in model units")
    parser.add_argument("--combined", help="Optional IGES containing all generated faces")
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument("--no-verify", action="store_true", help="Disable IGES read-back verification")
    args = parser.parse_args(argv)
    try:
        results = generate_section_faces(
            args.input_igs, args.x_list, args.offset, args.out,
            tolerance=args.tol, combined_igs=args.combined,
            overwrite=args.overwrite, verify_output=not args.no_verify,
        )
    except (SectionError, OSError, ValueError) as exc:
        parser.exit(1, "ERROR: {}\n".format(exc))
    for result in results:
        print("X={:g}, join={}, area={:.12g} -> {}".format(
            result.x, result.join_point, result.area, result.output_path
        ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
