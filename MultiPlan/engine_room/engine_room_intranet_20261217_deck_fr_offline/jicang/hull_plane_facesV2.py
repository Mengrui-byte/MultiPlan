"""Create bounded planar faces cut by a ship hull stored as IGES.

Each center point defines both the coordinate of an axis-aligned plane and the
seed used to choose one region after an open shell splits that plane.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple, Union


try:
    from OCC.Core.BOPAlgo import BOPAlgo_Splitter  # type: ignore[import-not-found]
    from OCC.Core.BRep import BRep_Builder, BRep_Tool  # type: ignore[import-not-found]
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common  # type: ignore[import-not-found]
    from OCC.Core.BRepBuilderAPI import (  # type: ignore[import-not-found]
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeSolid,
        BRepBuilderAPI_Sewing,
    )
    from OCC.Core.BRepCheck import BRepCheck_Analyzer  # type: ignore[import-not-found]
    from OCC.Core.BRepClass import BRepClass_FaceClassifier  # type: ignore[import-not-found]
    try:
        from OCC.Core.BRepGProp import brepgprop  # type: ignore[import-not-found]

        def _surface_properties(shape: Any, properties: Any) -> None:
            brepgprop.SurfaceProperties(shape, properties)

    except ImportError:
        from OCC.Core.BRepGProp import (  # type: ignore[import-not-found]
            brepgprop_SurfaceProperties,
        )

        def _surface_properties(shape: Any, properties: Any) -> None:
            brepgprop_SurfaceProperties(shape, properties)
    from OCC.Core.GProp import GProp_GProps  # type: ignore[import-not-found]
    from OCC.Core.gp import gp_Ax3, gp_Dir, gp_Pln, gp_Pnt  # type: ignore[import-not-found]
    from OCC.Core.IFSelect import IFSelect_RetDone  # type: ignore[import-not-found]
    from OCC.Core.IGESControl import (  # type: ignore[import-not-found]
        IGESControl_Reader,
        IGESControl_Writer,
    )
    try:
        from OCC.Core.BRepLib import breplib  # type: ignore[import-not-found]

        def _orient_closed_solid(solid: Any) -> bool:
            result = breplib.OrientClosedSolid(solid)
            return result is not False

    except ImportError:
        from OCC.Core.BRepLib import (  # type: ignore[import-not-found]
            breplib_OrientClosedSolid,
        )

        def _orient_closed_solid(solid: Any) -> bool:
            result = breplib_OrientClosedSolid(solid)
            return result is not False

    from OCC.Core.TopAbs import (  # type: ignore[import-not-found]
        TopAbs_FACE,
        TopAbs_IN,
        TopAbs_ON,
        TopAbs_SHELL,
        TopAbs_SOLID,
    )
    from OCC.Core.TopExp import TopExp_Explorer  # type: ignore[import-not-found]
    from OCC.Core.TopoDS import TopoDS_Compound  # type: ignore[import-not-found]

    try:
        from OCC.Core.TopoDS import topods  # type: ignore[import-not-found]

        def _as_face(shape: Any) -> Any:
            return topods.Face(shape)

        def _as_solid(shape: Any) -> Any:
            return topods.Solid(shape)

        def _as_shell(shape: Any) -> Any:
            return topods.Shell(shape)

    except ImportError:
        from OCC.Core.TopoDS import (  # type: ignore[import-not-found]
            topods_Face,
            topods_Shell,
            topods_Solid,
        )

        def _as_face(shape: Any) -> Any:
            return topods_Face(shape)

        def _as_solid(shape: Any) -> Any:
            return topods_Solid(shape)

        def _as_shell(shape: Any) -> Any:
            return topods_Shell(shape)

    OCC_IMPORT_ERROR: Optional[ImportError] = None
except ImportError as exc:
    OCC_IMPORT_ERROR = exc


Point = Tuple[float, float, float]
Bounds = Dict[str, Tuple[float, float]]

AXIS_INDEX = {"x": 0, "y": 1, "z": 2}
PLANE_AXES = {
    "x": ("y", "z"),
    "y": ("x", "z"),
    "z": ("x", "y"),
}


class HullPlaneError(RuntimeError):
    """Raised when a requested hull-limited face cannot be constructed."""


@dataclass(frozen=True)
class SliceDiagnostics:
    """Static facts collected while constructing one slice."""

    effective_method: str
    detected_solid_count: int
    promotion_attempted: bool
    promotion_succeeded: bool
    rectangle_area: float
    candidate_areas: Tuple[float, ...]
    selected_area: float
    selected_area_ratio: float


@dataclass(frozen=True)
class SliceResult:
    center: Point
    face: Any
    area: float
    method: str
    candidate_count: int
    diagnostics: SliceDiagnostics


def require_occ() -> None:
    if OCC_IMPORT_ERROR is None:
        return
    raise HullPlaneError(
        "pythonocc-core is not installed in this Python environment. "
        "Install it with Conda, for example: "
        "conda install -c conda-forge pythonocc-core"
    ) from OCC_IMPORT_ERROR


def read_iges(path: Union[os.PathLike, str]) -> Any:
    """Read all transferable IGES roots and return one TopoDS shape."""
    require_occ()
    file_path = os.fspath(path)
    if not os.path.isfile(file_path):
        raise HullPlaneError("Input IGES file does not exist: {}".format(file_path))

    reader = IGESControl_Reader()
    status = reader.ReadFile(file_path)
    if status != IFSelect_RetDone:
        raise HullPlaneError(
            "Failed to read IGES file (status={}): {}".format(status, file_path)
        )
    if reader.TransferRoots() == 0:
        raise HullPlaneError("IGES file has no transferable roots: {}".format(file_path))

    shape = reader.OneShape()
    if shape.IsNull():
        raise HullPlaneError("IGES transfer produced a null shape: {}".format(file_path))
    return shape


def write_iges(shape: Any, path: Union[os.PathLike, str]) -> None:
    """Write a face or a compound of faces as millimetre IGES geometry."""
    require_occ()
    output_path = os.path.abspath(os.fspath(path))
    parent = os.path.dirname(output_path)
    if parent:
        os.makedirs(parent, exist_ok=True)

    writer = IGESControl_Writer("MM", 0)
    added = writer.AddShape(shape)
    if added is False:
        raise HullPlaneError("IGES writer rejected the output shape")
    if writer.Write(output_path) in (False, 0):
        raise HullPlaneError("Failed to write IGES file: {}".format(output_path))


def count_faces(shape: Any) -> int:
    require_occ()
    return len(_subshapes(shape, TopAbs_FACE, _as_face))


def _subshapes(shape: Any, shape_type: Any, converter: Any) -> List[Any]:
    result: List[Any] = []
    explorer = TopExp_Explorer(shape, shape_type)
    while explorer.More():
        current = converter(explorer.Current())
        if not any(current.IsSame(existing) for existing in result):
            result.append(current)
        explorer.Next()
    return result


def _compound(shapes: Iterable[Any]) -> Any:
    items = list(shapes)
    if not items:
        raise HullPlaneError("Cannot create an empty compound")
    if len(items) == 1:
        return items[0]

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for shape in items:
        builder.Add(compound, shape)
    return compound


def _normalise_axis(axis: str) -> str:
    value = str(axis).strip().lower()
    if value not in AXIS_INDEX:
        raise HullPlaneError("axis must be one of: x, y, z")
    return value


def _normalise_center(center: Sequence[float]) -> Point:
    if len(center) != 3:
        raise HullPlaneError("Each center must contain exactly x, y, z")
    point = (float(center[0]), float(center[1]), float(center[2]))
    if not all(math.isfinite(value) for value in point):
        raise HullPlaneError("Center coordinates must be finite numbers")
    return point


def _normalise_bounds(
    axis: str,
    bounds: Mapping[str, Sequence[float]],
    tolerance: float,
) -> Bounds:
    result: Bounds = {}
    for coordinate in PLANE_AXES[axis]:
        if coordinate not in bounds:
            raise HullPlaneError(
                "Missing {} bounds for an axis={} plane".format(coordinate, axis)
            )
        pair = bounds[coordinate]
        if len(pair) != 2:
            raise HullPlaneError("{} bounds must contain min and max".format(coordinate))
        lower, upper = float(pair[0]), float(pair[1])
        if not math.isfinite(lower) or not math.isfinite(upper):
            raise HullPlaneError("{} bounds must be finite".format(coordinate))
        if upper - lower <= 10.0 * tolerance:
            raise HullPlaneError(
                "{}_max must exceed {}_min by more than 10 * tolerance".format(
                    coordinate, coordinate
                )
            )
        result[coordinate] = (lower, upper)
    return result


def _validate_center_in_bounds(
    axis: str,
    center: Point,
    bounds: Bounds,
    tolerance: float,
) -> None:
    for coordinate in PLANE_AXES[axis]:
        value = center[AXIS_INDEX[coordinate]]
        lower, upper = bounds[coordinate]
        if not lower + tolerance < value < upper - tolerance:
            raise HullPlaneError(
                "Center {}={} must lie strictly inside [{}, {}]".format(
                    coordinate, value, lower, upper
                )
            )


def make_clipping_face(axis: str, center: Sequence[float], bounds: Bounds) -> Any:
    """Create the exact axis-aligned rectangular carrier face for one slice."""
    require_occ()
    axis = _normalise_axis(axis)
    point = _normalise_center(center)

    if axis == "x":
        # Plane UV coordinates are global Y/Z.
        plane = gp_Pln(
            gp_Ax3(
                gp_Pnt(point[0], 0.0, 0.0),
                gp_Dir(1.0, 0.0, 0.0),
                gp_Dir(0.0, 1.0, 0.0),
            )
        )
        u_min, u_max = bounds["y"]
        v_min, v_max = bounds["z"]
    elif axis == "y":
        # Plane UV coordinates are global Z/X.
        plane = gp_Pln(
            gp_Ax3(
                gp_Pnt(0.0, point[1], 0.0),
                gp_Dir(0.0, 1.0, 0.0),
                gp_Dir(0.0, 0.0, 1.0),
            )
        )
        u_min, u_max = bounds["z"]
        v_min, v_max = bounds["x"]
    else:
        # Plane UV coordinates are global X/Y.
        plane = gp_Pln(
            gp_Ax3(
                gp_Pnt(0.0, 0.0, point[2]),
                gp_Dir(0.0, 0.0, 1.0),
                gp_Dir(1.0, 0.0, 0.0),
            )
        )
        u_min, u_max = bounds["x"]
        v_min, v_max = bounds["y"]

    maker = BRepBuilderAPI_MakeFace(plane, u_min, u_max, v_min, v_max)
    if not maker.IsDone():
        raise HullPlaneError("Failed to create the clipping rectangle")
    face = maker.Face()
    if face.IsNull():
        raise HullPlaneError("Clipping rectangle is null")
    return face


def face_area(face: Any) -> float:
    props = GProp_GProps()
    _surface_properties(face, props)
    return float(props.Mass())


def _extract_valid_faces(shape: Any, tolerance: float) -> List[Any]:
    faces = _subshapes(shape, TopAbs_FACE, _as_face)
    minimum_area = max(100.0 * tolerance * tolerance, 1.0e-12)
    valid: List[Any] = []
    for face in faces:
        if not BRepCheck_Analyzer(face).IsValid():
            raise HullPlaneError("A boolean operation produced an invalid face")
        area = face_area(face)
        if math.isfinite(area) and area > minimum_area:
            valid.append(face)
    return valid


def _promote_closed_face_set_to_solid(hull: Any, tolerance: float) -> Optional[Any]:
    """Sew one complete closed face set and conservatively promote it to Solid.

    Face-mode IGES commonly loses the Solid/Shell container. Promotion is only
    accepted when sewing yields exactly one closed shell containing every face;
    multiple shells may represent voids or separate bodies and remain on the
    seed-based split path.
    """
    try:
        sewing = BRepBuilderAPI_Sewing(tolerance)
        sewing.Add(hull)
        sewing.Perform()
        sewed = sewing.SewedShape()
        if sewed.IsNull():
            return None

        shells = _subshapes(sewed, TopAbs_SHELL, _as_shell)
        if len(shells) != 1:
            return None
        shell = shells[0]
        if not BRep_Tool.IsClosed(shell):
            return None
        if not BRepCheck_Analyzer(shell).IsValid():
            return None

        all_faces = _subshapes(sewed, TopAbs_FACE, _as_face)
        shell_faces = _subshapes(shell, TopAbs_FACE, _as_face)
        if not all_faces or len(all_faces) != len(shell_faces):
            return None

        maker = BRepBuilderAPI_MakeSolid(shell)
        if not maker.IsDone():
            return None
        solid = maker.Solid()
        if solid.IsNull() or not _orient_closed_solid(solid):
            return None
        if not BRepCheck_Analyzer(solid).IsValid():
            return None
        return solid
    except Exception:
        # Sewing is an optional closed-hull optimisation. Open or damaged hulls
        # continue through the splitter, which has explicit seed semantics.
        return None


def _select_seed_face(
    faces: Sequence[Any],
    center: Point,
    tolerance: float,
    operation: str,
) -> Any:
    seed = gp_Pnt(*center)
    inside: List[Any] = []
    on_boundary: List[Any] = []
    for face in faces:
        state = BRepClass_FaceClassifier(face, seed, tolerance).State()
        if state == TopAbs_IN:
            inside.append(face)
        elif state == TopAbs_ON:
            on_boundary.append(face)

    if on_boundary:
        raise HullPlaneError(
            "Center {} lies on a hull cut or clipping boundary during {}. "
            "Move the center into the region to keep.".format(center, operation)
        )
    if not inside:
        raise HullPlaneError(
            "Center {} is not inside any face produced by {}. "
            "For a closed solid, the center must also be inside the hull.".format(
                center, operation
            )
        )
    if len(inside) > 1:
        raise HullPlaneError(
            "Center {} ambiguously selects {} overlapping faces during {}".format(
                center, len(inside), operation
            )
        )
    return inside[0]


def _common_with_solids(
    rectangle: Any,
    solids: Sequence[Any],
    center: Point,
    tolerance: float,
) -> Tuple[Any, int, Tuple[float, ...]]:
    operation = BRepAlgoAPI_Common(rectangle, _compound(solids))
    if hasattr(operation, "SetNonDestructive"):
        operation.SetNonDestructive(True)
    if hasattr(operation, "SetFuzzyValue"):
        operation.SetFuzzyValue(tolerance)
    operation.Build()
    if not operation.IsDone():
        raise HullPlaneError("Boolean common with the hull solid failed")

    candidates = _extract_valid_faces(operation.Shape(), tolerance)
    if not candidates:
        raise HullPlaneError(
            "The clipping rectangle does not intersect the hull solid at {}".format(
                center
            )
        )
    return (
        _select_seed_face(candidates, center, tolerance, "solid intersection"),
        len(candidates),
        tuple(face_area(face) for face in candidates),
    )


def _extract_section_edges(
    hull: Any,
    plane_point: Point,
    plane_normal: Tuple[float, float, float],
    tolerance: float,
) -> List[Any]:
    """Extract intersection edges between hull and a plane."""
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopoDS import topods as _topods_edge
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCC.Core.gp import gp_Pln, gp_Ax3, gp_Dir

    try:
        _topods_edge.Edge
    except AttributeError:
        # older pythonocc
        from OCC.Core.TopoDS import topods_Edge
        def _as_edge(s): return topods_Edge(s)
    else:
        from OCC.Core.TopoDS import topods
        def _as_edge(s): return topods.Edge(s)

    plane = gp_Pln(gp_Ax3(
        gp_Pnt(*plane_point),
        gp_Dir(*plane_normal)
    ))
    # Use very large bounds for the section plane to capture all intersections
    large = 1e6
    plane_face = BRepBuilderAPI_MakeFace(plane, -large, large, -large, large).Face()
    section = BRepAlgoAPI_Section(hull, plane_face)
    section.ComputePCurveOn1(True)
    section.Approximation(True)
    section.Build()
    if not section.IsDone():
        return []
    
    edges = []
    exp = TopExp_Explorer(section.Shape(), TopAbs_EDGE)
    while exp.More():
        edge = _as_edge(exp.Current())
        # Filter out zero-length edges
        from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
        curve = BRepAdaptor_Curve(edge)
        t0 = curve.FirstParameter()
        t1 = curve.LastParameter()
        if t1 - t0 > tolerance:
            edges.append(edge)
        exp.Next()
    return edges


def _split_face_by_edges(
    rectangle: Any,
    cutting_edges: List[Any],
    center: Point,
    tolerance: float,
) -> Tuple[Any, int, Tuple[float, ...]]:
    """Use explicit edges to split the rectangle face."""
    from OCC.Core.TopoDS import TopoDS_Compound
    from OCC.Core.BRep import BRep_Builder
    
    if not cutting_edges:
        raise HullPlaneError("No cutting edges available for fallback split")
    
    builder = BRep_Builder()
    edge_compound = TopoDS_Compound()
    builder.MakeCompound(edge_compound)
    for e in cutting_edges:
        builder.Add(edge_compound, e)
    
    splitter = BOPAlgo_Splitter()
    splitter.SetNonDestructive(True)
    splitter.SetFuzzyValue(tolerance)
    splitter.AddArgument(rectangle)
    splitter.AddTool(edge_compound)
    splitter.Perform()
    
    if splitter.HasErrors():
        raise HullPlaneError("Fallback edge-split operation failed")
    
    candidates = _extract_valid_faces(splitter.Shape(), tolerance)
    if not candidates:
        raise HullPlaneError("Fallback edge-split produced no face at {}".format(center))
    
    return (
        _select_seed_face(candidates, center, tolerance, "edge split"),
        len(candidates),
        tuple(face_area(face) for face in candidates),
    )


def _split_with_hull(
    rectangle: Any,
    hull: Any,
    center: Point,
    tolerance: float,
    allow_unsplit: bool,
) -> Tuple[Any, int, Tuple[float, ...]]:
    splitter = BOPAlgo_Splitter()
    splitter.SetNonDestructive(True)
    splitter.SetFuzzyValue(tolerance)
    splitter.AddArgument(rectangle)
    splitter.AddTool(hull)
    splitter.Perform()
    if splitter.HasErrors():
        raise HullPlaneError("Hull/plane split operation failed")

    candidates = _extract_valid_faces(splitter.Shape(), tolerance)
    if not candidates:
        raise HullPlaneError("Hull/plane split produced no face at {}".format(center))
    if len(candidates) == 1 and not allow_unsplit:
        raise HullPlaneError(
            "The hull did not partition the clipping rectangle at {}. "
            "Check the plane position and bounds. If the whole rectangle is "
            "intentionally inside the hull, set allow_unsplit=True.".format(center)
        )
    if len(candidates) == 1 and allow_unsplit:
        # Fallback: try extracting section edges from hull and splitting with those
        # The hull shell may consist of faces that are tangent to the plane
        # (lying exactly on Y boundaries), which prevents 3D split from working.
        from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
        from OCC.Core.gp import gp_Pln, gp_Ax3, gp_Dir
        
        # Determine plane parameters from the rectangle
        rect_surf = BRepAdaptor_Surface(rectangle)
        plane = rect_surf.Plane()
        normal = plane.Axis().Direction()
        location = plane.Location()
        plane_point = (location.X(), location.Y(), location.Z())
        plane_normal = (normal.X(), normal.Y(), normal.Z())
        
        try:
            cutting_edges = _extract_section_edges(hull, plane_point, plane_normal, tolerance)
            if cutting_edges:
                return _split_face_by_edges(rectangle, cutting_edges, center, tolerance)
        except HullPlaneError:
            pass  # Fallback failed, return the unsplit result below
        
    return (
        _select_seed_face(candidates, center, tolerance, "shell split"),
        len(candidates),
        tuple(face_area(face) for face in candidates),
    )


def build_hull_faces(
    hull: Any,
    axis: str,
    centers: Iterable[Sequence[float]],
    bounds: Mapping[str, Sequence[float]],
    tolerance: float = 1.0e-3,
    method: str = "auto",
    allow_unsplit: bool = False,
) -> List[SliceResult]:
    """Build one selected hull-limited face for every center point.

    ``axis`` denotes the plane normal: x means X=constant (a YZ plane), and
    similarly for y and z. In split mode, each center is also the seed that
    chooses which side of an open shell section is retained.
    """
    require_occ()
    axis = _normalise_axis(axis)
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise HullPlaneError("tolerance must be a positive finite number")
    method = str(method).strip().lower()
    if method not in {"auto", "solid", "split"}:
        raise HullPlaneError("method must be one of: auto, solid, split")
    if hull.IsNull():
        raise HullPlaneError("Hull shape is null")

    normalised_bounds = _normalise_bounds(axis, bounds, tolerance)
    normalised_centers = [_normalise_center(center) for center in centers]
    if not normalised_centers:
        raise HullPlaneError("At least one center point is required")
    for center in normalised_centers:
        _validate_center_in_bounds(axis, center, normalised_bounds, tolerance)

    solids = _subshapes(hull, TopAbs_SOLID, _as_solid)
    detected_solid_count = len(solids)
    promotion_attempted = False
    promotion_succeeded = False
    if not solids and method != "split":
        promotion_attempted = True
        promoted_solid = _promote_closed_face_set_to_solid(hull, tolerance)
        if promoted_solid is not None:
            solids = [promoted_solid]
            promotion_succeeded = True
    if method == "solid" and not solids:
        raise HullPlaneError(
            "method=solid requires a Solid or one sewable, closed Shell in the IGES model"
        )
    effective_method = "solid" if method == "solid" or (method == "auto" and solids) else "split"

    results: List[SliceResult] = []
    for index, center in enumerate(normalised_centers, start=1):
        try:
            rectangle = make_clipping_face(axis, center, normalised_bounds)
            rectangle_area = face_area(rectangle)
            if effective_method == "solid":
                face, candidate_count, candidate_areas = _common_with_solids(
                    rectangle, solids, center, tolerance
                )
            else:
                face, candidate_count, candidate_areas = _split_with_hull(
                    rectangle, hull, center, tolerance, allow_unsplit
                )
            selected_area = face_area(face)
            diagnostics = SliceDiagnostics(
                effective_method=effective_method,
                detected_solid_count=detected_solid_count,
                promotion_attempted=promotion_attempted,
                promotion_succeeded=promotion_succeeded,
                rectangle_area=rectangle_area,
                candidate_areas=candidate_areas,
                selected_area=selected_area,
                selected_area_ratio=(
                    selected_area / rectangle_area if rectangle_area > 0.0 else 0.0
                ),
            )
            results.append(
                SliceResult(
                    center=center,
                    face=face,
                    area=selected_area,
                    method=effective_method,
                    candidate_count=candidate_count,
                    diagnostics=diagnostics,
                )
            )
        except HullPlaneError as exc:
            raise HullPlaneError("Center #{} {}: {}".format(index, center, exc)) from exc
    return results


def export_results(
    results: Sequence[SliceResult],
    output_path: Union[os.PathLike, str],
    verify: bool = True,
) -> int:
    if not results:
        raise HullPlaneError("There are no faces to export")
    output_shape = _compound(result.face for result in results)
    write_iges(output_shape, output_path)

    if not verify:
        return len(results)
    imported = read_iges(output_path)
    imported_count = count_faces(imported)
    if imported_count < len(results):
        raise HullPlaneError(
            "IGES round-trip verification found {} face(s), expected at least {}".format(
                imported_count, len(results)
            )
        )
    return imported_count


def run_job(
    input_path: Union[os.PathLike, str],
    output_path: Union[os.PathLike, str],
    axis: str,
    centers: Iterable[Sequence[float]],
    bounds: Mapping[str, Sequence[float]],
    tolerance: float = 1.0e-3,
    method: str = "auto",
    allow_unsplit: bool = False,
    verify: bool = True,
) -> Tuple[List[SliceResult], int]:
    input_resolved = os.path.normcase(os.path.abspath(os.fspath(input_path)))
    output_resolved = os.path.normcase(os.path.abspath(os.fspath(output_path)))
    if input_resolved == output_resolved:
        raise HullPlaneError("Output path must not overwrite the input IGES file")

    hull = read_iges(input_path)
    results = build_hull_faces(
        hull=hull,
        axis=axis,
        centers=centers,
        bounds=bounds,
        tolerance=tolerance,
        method=method,
        allow_unsplit=allow_unsplit,
    )
    imported_count = export_results(results, output_path, verify=verify)
    return results, imported_count


def generate_hull_plane_faces(
    shape_igs_path: Union[os.PathLike, str],
    plane_axis: str,
    center_points: Iterable[Sequence[float]],
    output_igs_path: Union[os.PathLike, str] = "section_faces.igs",
    *,
    x_min: Optional[float] = None,
    x_max: Optional[float] = None,
    y_min: Optional[float] = None,
    y_max: Optional[float] = None,
    z_min: Optional[float] = None,
    z_max: Optional[float] = None,
    tolerance: float = 1.0e-3,
    method: str = "auto",
    allow_unsplit: bool = True,
    verify_output: bool = True,
) -> Tuple[List[SliceResult], int]:
    """Generate hull-limited plane faces using explicit function parameters.

    Args:
        shape_igs_path: Input ship-hull IGS/IGES path.
        plane_axis: Plane normal, one of ``"x"``, ``"y"`` or ``"z"``.
            ``"x"`` creates X=constant YZ planes, and so on.
        center_points: Sequence of ``(x, y, z)`` points. Each point fixes the
            plane position and selects the region retained for an open hull.
        output_igs_path: Destination IGS/IGES path.
        x_min/x_max, y_min/y_max, z_min/z_max: Coordinate clipping limits.
            Only the two coordinates lying in the selected plane are required.
        tolerance: OCC modelling and classification tolerance.
        method: ``"auto"``, ``"solid"`` or ``"split"``.
        allow_unsplit: Accept a full clipping rectangle when an open hull does
            not partition it.
        verify_output: Read the output IGES back and verify its face count.

    Returns:
        ``(slice_results, imported_face_count)``. One SliceResult is returned
        for each center point.
    """
    axis = _normalise_axis(plane_axis)
    parameter_bounds = {
        "x": (x_min, x_max),
        "y": (y_min, y_max),
        "z": (z_min, z_max),
    }
    bounds: Bounds = {}
    for coordinate in PLANE_AXES[axis]:
        lower, upper = parameter_bounds[coordinate]
        if lower is None or upper is None:
            raise HullPlaneError(
                "plane_axis={} requires {}_min and {}_max".format(
                    axis, coordinate, coordinate
                )
            )
        bounds[coordinate] = (lower, upper)

    return run_job(
        input_path=shape_igs_path,
        output_path=output_igs_path,
        axis=axis,
        centers=center_points,
        bounds=bounds,
        tolerance=tolerance,
        method=method,
        allow_unsplit=allow_unsplit,
        verify=verify_output,
    )
if __name__ == '__main__':

    generate_hull_plane_faces(
        "H2860_shape.igs",
        "z",
        [(60000,0,23494),],
        # [(60000,0,2500),(60000,0,5195),(60000,0,8806),(60000,0,13126),(60000,0,18310),(60000,0,23494),(60000,0,26950)],
        "section_faces_2.igs",
        x_min=37130,
        x_max=78480,
        y_min=-30000,
        y_max=30000
    )
    # generate_hull_plane_faces(
    #     "shape_2.igs",
    #     "x",
    #     [(50000,0,2300),(70000,0,2300)],
    #     "section_faces_1.igs",
    #     z_min=-10000,
    #     z_max=33000,
    #     y_min=-28000,
    #     y_max=28000
    # )
    # generate_hull_plane_faces(
    #     "shape_2.igs",
    #     "y",
    #     [(60000,7770,30000),(60000,23100,30000),(60000,-7770,30000),(60000,-23100,30000)],
    #     "section_faces_2.igs",
    #     z_min=-10000,
    #     z_max=33000,
    #     x_min=50000,
    #     x_max=70000
    # )
