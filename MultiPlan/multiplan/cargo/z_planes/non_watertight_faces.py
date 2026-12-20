#!/usr/bin/env python3
"""Extract boundary edges from external OCC faces and append them to OCX panels."""

from __future__ import annotations

import math
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BOPAlgo import BOPAlgo_MakerVolume
from OCC.Core.BRep import BRep_Builder
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_Sewing,
    BRepBuilderAPI_Transform,
)
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepClass3d import BRepClass3d_SolidClassifier
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GCPnts import GCPnts_UniformAbscissa
from OCC.Core.GProp import GProp_GProps
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IGESData import IGESData_IGESWriter, IGESData_Protocol
from OCC.Core.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCC.Core.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_OUT,
    TopAbs_SOLID,
)
from OCC.Core.TopExp import topexp
from OCC.Core.TopTools import (
    TopTools_IndexedMapOfShape,
    TopTools_ListIteratorOfListOfShape,
)
from OCC.Core.TopoDS import Edge, Face, Solid, TopoDS_Compound
from OCC.Core.gp import gp_Trsf, gp_Vec


DEFAULT_REFERENCE = "WBT.igs"
DEFAULT_SHAPE = "shape.igs"
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
DEFAULT_OCX_UNIT = "Um"
DEFAULT_OCX_COORDINATE_SCALE = 0.001
Bounds = Tuple[float, float, float, float, float, float]
Point3 = Tuple[float, float, float]

ET.register_namespace("ocx", OCX_NS)


@dataclass
class PlaneInfo:
    point: Point3
    normal: Point3
    bounds: Bounds
    shape: object


@dataclass
class ClosedRegion:
    index: int
    solid: object
    face_count: int
    volume: float
    boundary_planes: List[PlaneInfo]


@dataclass
class Patch:
    source_face: int
    region: int
    patch_in_result: int
    area: float
    method: str
    shape: object


@dataclass
class MergedFace:
    source_faces: Tuple[int, ...]
    regions: Tuple[int, ...]
    source_patches: Tuple[Tuple[int, int, int], ...]
    methods: Tuple[str, ...]
    area: float
    shape: object


@dataclass(frozen=True)
class ExtractionOptions:
    sew_tolerance: float = 0.001
    boolean_tolerance: float = 0.001
    boundary_offset: float = 0.01
    min_area: float = 0.0001
    shape_tolerance: float = 70
    shape_match_ratio: float = 0.4
    edge_samples: int = 10
    ocx_coordinate_scale: float = DEFAULT_OCX_COORDINATE_SCALE
    ocx_coordinate_unit: str = DEFAULT_OCX_UNIT


@dataclass
class ExtractionContext:
    reference_path: Path
    comparison_path: Path
    reference_face_count: int
    regions: List[ClosedRegion]
    shape_faces: List[object]
    free_edge_count: int
    multiple_edge_count: int
    options: ExtractionOptions


@dataclass
class ExtractionResult:
    source_patches: List[Patch]
    merged_faces: List[MergedFace]
    all_boundary_edges: List[object]
    boundary_edges: List[object]
    removed_edges: List[object]
    shared_edge_count: int
    watertight_node: ET.Element


def shape_map(shape, shape_type) -> TopTools_IndexedMapOfShape:
    result = TopTools_IndexedMapOfShape()
    if shape is not None and not shape.IsNull():
        topexp.MapShapes(shape, shape_type, result)
    return result


def mapped_faces(shape) -> List[object]:
    faces = shape_map(shape, TopAbs_FACE)
    return [Face(faces.FindKey(i)) for i in range(1, faces.Size() + 1)]


def mapped_edges(shape) -> List[object]:
    edges = shape_map(shape, TopAbs_EDGE)
    return [Edge(edges.FindKey(i)) for i in range(1, edges.Size() + 1)]


def mapped_solids(shape) -> List[object]:
    solids = shape_map(shape, TopAbs_SOLID)
    return [Solid(solids.FindKey(i)) for i in range(1, solids.Size() + 1)]


def shape_bounds(shape) -> Bounds:
    box = Bnd_Box()
    brepbndlib.Add(shape, box)
    if box.IsVoid():
        raise RuntimeError("Cannot calculate a shape bounding box.")
    return box.Get()


def surface_area(shape) -> float:
    props = GProp_GProps()
    brepgprop.SurfaceProperties(shape, props)
    return abs(props.Mass())


def signed_volume(shape) -> float:
    props = GProp_GProps()
    brepgprop.VolumeProperties(shape, props)
    return props.Mass()


def edge_length(edge) -> float:
    props = GProp_GProps()
    brepgprop.LinearProperties(edge, props)
    return abs(props.Mass())


def read_iges(path: Path) -> IGESControl_Reader:
    path = path.expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError("IGES file not found: {}".format(path))
    if path.suffix.lower() not in {".igs", ".iges"}:
        raise ValueError("Expected an .igs or .iges file: {}".format(path))
    reader = IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError("Failed to read IGES file: {}".format(path))
    if reader.TransferRoots() <= 0 or reader.NbShapes() <= 0:
        raise RuntimeError("IGES has no transferable shapes: {}".format(path))
    return reader


def plane_info(face) -> Optional[PlaneInfo]:
    surface = BRepAdaptor_Surface(face, True)
    if surface.GetType() != GeomAbs_Plane:
        return None
    plane = surface.Plane()
    point = plane.Location()
    normal = plane.Axis().Direction()
    return PlaneInfo(
        (point.X(), point.Y(), point.Z()),
        (normal.X(), normal.Y(), normal.Z()),
        shape_bounds(face),
        face,
    )


def write_diagnostic_edges_iges(path: Path, edges: Sequence[object]) -> None:
    """Export the actual trimmed edges without losing small coordinate gaps."""
    if not edges:
        raise ValueError("No diagnostic edges to export.")
    writer = IGESControl_Writer("MM", 0)
    for index, edge in enumerate(edges, start=1):
        if edge is None or edge.IsNull() or not writer.AddShape(edge):
            raise RuntimeError("Failed to add diagnostic edge #{} to IGES.".format(index))
    writer.ComputeModel()
    model = writer.Model()
    serializer = IGESData_IGESWriter(model)
    serializer.FloatWriter().SetFormat("%.17g", True)
    serializer.SendModel(IGESData_Protocol.DownCast(model.Protocol()))
    success, payload = serializer.Print()
    if not success or not payload:
        raise RuntimeError("Failed to serialize diagnostic IGES: {}".format(path))
    # Python file I/O also supports Chinese directory names on Windows.
    with path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write(payload)


def export_sewing_edge_diagnostics(
    sewing: BRepBuilderAPI_Sewing, reference_path: Optional[Path] = None
) -> str:
    """Save individual and combined IGES files in a separate folder per failure."""
    reference_path = _input_path(reference_path, DEFAULT_REFERENCE)
    root = reference_path.parent / (reference_path.stem + "_topology_diagnostics")
    root.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(
        prefix=datetime.now().strftime("%Y%m%d_%H%M%S_"), dir=str(root)
    ))
    details = ["Topology diagnostic directory: {}".format(directory)]
    for stem, count, get_edge in (
        ("free_edge", sewing.NbFreeEdges(), sewing.FreeEdge),
        ("multiple_edge", sewing.NbMultipleEdges(), sewing.MultipleEdge),
    ):
        if not count:
            continue
        edges = []
        for index in range(1, count + 1):
            filename = "{}_{:04d}.igs".format(stem, index)
            try:
                edge = get_edge(index)
            except Exception as error:
                details.append("{}: edge retrieval failed: {}".format(filename, error))
                continue
            # Keep the edge for the combined export even if its individual write fails.
            edges.append(edge)
            try:
                write_diagnostic_edges_iges(directory / filename, [edge])
                details.append("Exported {}".format(filename))
            except Exception as error:
                details.append("{}: export failed: {}".format(filename, error))
        if edges:
            filename = "all_{}s.igs".format(stem)
            try:
                write_diagnostic_edges_iges(directory / filename, edges)
                details.append("Exported {} ({}/{} edges)".format(filename, len(edges), count))
            except Exception as error:
                details.append("{}: export failed: {}".format(filename, error))
    return "\n".join(details)


def build_closed_regions(
    reference_faces: Sequence[object],
    tolerance: float,
    reference_path: Optional[Path] = None,
) -> Tuple[List[ClosedRegion], int, int]:
    sewing = BRepBuilderAPI_Sewing()
    sewing.SetTolerance(tolerance)
    for face in reference_faces:
        sewing.Add(face)
    sewing.Perform()
    free_edges = sewing.NbFreeEdges()
    multiple_edges = sewing.NbMultipleEdges()
    if free_edges or multiple_edges:
        message = (
            "Reference topology is not closed/manifold: free edges={}, "
            "multiple edges={}. Skipping MakerVolume to avoid hang on unclosed input.".format(free_edges, multiple_edges)
        )
        try:
            diagnostics = export_sewing_edge_diagnostics(sewing, reference_path)
        except Exception as error:
            diagnostics = "Topology diagnostic export failed: {}".format(error)
        import warnings
        warnings.warn(message + "\n" + diagnostics)
        return [], free_edges, multiple_edges

    # MakerVolume splits intersecting reference faces into finite solid cells.
    maker = BOPAlgo_MakerVolume()
    maker.SetIntersect(True)
    maker.SetAvoidInternalShapes(True)
    maker.SetFuzzyValue(tolerance)
    maker.SetNonDestructive(True)
    maker.SetRunParallel(False)
    for face in reference_faces:
        maker.AddArgument(face)
    maker.Perform()
    if maker.HasErrors():
        raise RuntimeError("Reference volume construction failed.")

    solids = mapped_solids(maker.Shape())
    if not solids:
        raise RuntimeError("Reference volume construction produced no regions.")

    regions: List[ClosedRegion] = []
    for index, solid in enumerate(solids, start=1):
        if signed_volume(solid) < 0.0:
            solid.Reverse()
        volume = signed_volume(solid)
        if volume <= 0.0 or not BRepCheck_Analyzer(solid).IsValid():
            raise RuntimeError(
                "Closed region #{} is invalid (volume={:.17g}).".format(
                    index, volume
                )
            )
        classifier = BRepClass3d_SolidClassifier(solid)
        classifier.PerformInfinitePoint(tolerance)
        if classifier.State() != TopAbs_OUT:
            raise RuntimeError(
                "Closed region #{} has inconsistent orientation.".format(index)
            )
        faces = mapped_faces(solid)
        boundaries = [
            info for info in (plane_info(face) for face in faces) if info
        ]
        regions.append(
            ClosedRegion(index, solid, len(faces), volume, boundaries)
        )
    return regions, free_edges, multiple_edges


def bounds_overlap(first: Bounds, second: Bounds, tolerance: float) -> bool:
    return not (
        first[3] < second[0] - tolerance
        or second[3] < first[0] - tolerance
        or first[4] < second[1] - tolerance
        or second[4] < first[1] - tolerance
        or first[5] < second[2] - tolerance
        or second[5] < first[2] - tolerance
    )


def planes_are_coplanar(
    first: PlaneInfo, second: PlaneInfo, tolerance: float
) -> bool:
    dot = sum(a * b for a, b in zip(first.normal, second.normal))
    if abs(abs(dot) - 1.0) > 1.0e-8:
        return False
    delta = tuple(b - a for a, b in zip(first.point, second.point))
    distance = abs(sum(a * b for a, b in zip(delta, first.normal)))
    return distance <= tolerance and bounds_overlap(
        first.bounds, second.bounds, tolerance
    )


def coplanar_boundaries(
    target_plane: PlaneInfo, region: ClosedRegion, tolerance: float
) -> List[PlaneInfo]:
    return [
        boundary
        for boundary in region.boundary_planes
        if planes_are_coplanar(target_plane, boundary, tolerance)
    ]


def run_boolean(operation, tolerance: float) -> Tuple[bool, Optional[object]]:
    operation.SetNonDestructive(True)
    operation.SetFuzzyValue(tolerance)
    operation.SetRunParallel(False)
    operation.Build()
    if not operation.IsDone() or operation.HasErrors():
        return False, None
    result = operation.Shape()
    return (True, None) if result is None or result.IsNull() else (True, result)


def boolean_common(first, second, tolerance: float):
    return run_boolean(BRepAlgoAPI_Common(first, second), tolerance)


def boolean_cut(first, second, tolerance: float):
    return run_boolean(BRepAlgoAPI_Cut(first, second), tolerance)


def translated(shape, normal: Point3, distance: float):
    transform = gp_Trsf()
    transform.SetTranslation(
        gp_Vec(
            normal[0] * distance,
            normal[1] * distance,
            normal[2] * distance,
        )
    )
    return BRepBuilderAPI_Transform(shape, transform, True).Shape()


def strict_planar_common(
    face,
    region: ClosedRegion,
    target_plane: PlaneInfo,
    boolean_tolerance: float,
    boundary_offset: float,
) -> Optional[object]:
    minus = translated(face, target_plane.normal, -boundary_offset)
    plus = translated(face, target_plane.normal, boundary_offset)
    minus_ok, minus_result = boolean_common(
        minus, region.solid, boolean_tolerance
    )
    plus_ok, plus_result = boolean_common(
        plus, region.solid, boolean_tolerance
    )
    if not minus_ok or not plus_ok:
        raise RuntimeError("Two-sided Boolean fallback failed.")
    if minus_result is None or plus_result is None:
        return None
    minus_result = translated(
        minus_result, target_plane.normal, boundary_offset
    )
    plus_result = translated(
        plus_result, target_plane.normal, -boundary_offset
    )
    overlap_ok, overlap = boolean_common(
        minus_result, plus_result, boolean_tolerance
    )
    if not overlap_ok:
        raise RuntimeError("Failed to intersect fallback results.")
    return overlap


def remove_coplanar_boundaries(
    face,
    boundaries: Sequence[PlaneInfo],
    boolean_tolerance: float,
) -> Optional[object]:
    result = face
    for boundary in boundaries:
        cut_ok, result = boolean_cut(
            result, boundary.shape, boolean_tolerance
        )
        if not cut_ok:
            raise RuntimeError("Failed to remove a coplanar boundary area.")
        if result is None:
            break
    return result


def validate_disjoint_regions(
    regions: Sequence[ClosedRegion], tolerance: float
) -> None:
    volume_tolerance = max(tolerance ** 3, 1.0e-12)
    for first_index in range(len(regions)):
        for second_index in range(first_index + 1, len(regions)):
            success, overlap = boolean_common(
                regions[first_index].solid,
                regions[second_index].solid,
                tolerance,
            )
            if not success:
                raise RuntimeError("Failed to check closed-region overlap.")
            if (
                overlap is not None
                and abs(signed_volume(overlap)) > volume_tolerance
            ):
                raise RuntimeError(
                    "Closed regions #{} and #{} overlap or are nested.".format(
                        regions[first_index].index,
                        regions[second_index].index,
                    )
                )


def classify_target_faces(
    target_faces: Sequence[object],
    regions: Sequence[ClosedRegion],
    boolean_tolerance: float,
    boundary_offset: float,
    min_area: float,
) -> List[Patch]:
    patches: List[Patch] = []
    plane_tolerance = max(boolean_tolerance * 2.0, 1.0e-9)
    for face_index, face in enumerate(target_faces, start=1):
        target_plane = plane_info(face)
        if target_plane is None:
            raise RuntimeError(
                "Target face #{} is not planar.".format(face_index)
            )
        for region in regions:
            boundaries = coplanar_boundaries(
                target_plane, region, plane_tolerance
            )
            candidate = face
            method = "direct"
            if boundaries:
                method = "boundary-cut"
                candidate = remove_coplanar_boundaries(
                    face, boundaries, boolean_tolerance
                )
                if candidate is None:
                    continue
            success, result = boolean_common(
                candidate, region.solid, boolean_tolerance
            )
            if not success:
                method += "+strict-fallback"
                result = strict_planar_common(
                    candidate,
                    region,
                    target_plane,
                    boolean_tolerance,
                    boundary_offset,
                )
            for patch_index, result_face in enumerate(
                mapped_faces(result), start=1
            ):
                area = surface_area(result_face)
                if area >= min_area:
                    patches.append(
                        Patch(
                            face_index,
                            region.index,
                            patch_index,
                            area,
                            method,
                            result_face,
                        )
                    )
    return patches


def history_modified_shapes(history, shape) -> List[object]:
    modified = history.Modified(shape)
    iterator = TopTools_ListIteratorOfListOfShape(modified)
    result: List[object] = []
    while iterator.More():
        result.append(iterator.Value())
        iterator.Next()
    if result or history.IsRemoved(shape):
        return result
    return [shape]


def make_merged_face(
    shape, contributors: Sequence[Patch], area: Optional[float] = None
) -> MergedFace:
    return MergedFace(
        tuple(sorted({patch.source_face for patch in contributors})),
        tuple(sorted({patch.region for patch in contributors})),
        tuple(
            (
                patch.source_face,
                patch.region,
                patch.patch_in_result,
            )
            for patch in contributors
        ),
        tuple(sorted({patch.method for patch in contributors})),
        surface_area(shape) if area is None else area,
        shape,
    )


def map_contributors(
    patches: Sequence[Patch],
    sewing: BRepBuilderAPI_Sewing,
    unifier: ShapeUpgrade_UnifySameDomain,
    unified_faces: Sequence[object],
) -> List[List[Tuple[int, Patch]]]:
    contributors: List[List[Tuple[int, Patch]]] = [
        [] for _ in unified_faces
    ]
    history = unifier.History()
    for patch_index, patch in enumerate(patches):
        sewed_patch = (
            sewing.Modified(patch.shape)
            if sewing.IsModified(patch.shape)
            else patch.shape
        )
        matches = set()
        for sewed_face in mapped_faces(sewed_patch):
            for changed_shape in history_modified_shapes(
                history, sewed_face
            ):
                for changed_face in mapped_faces(changed_shape):
                    for output_index, output_face in enumerate(unified_faces):
                        if changed_face.IsSame(output_face):
                            matches.add(output_index)
        if len(matches) != 1:
            raise RuntimeError(
                "Input patch #{} maps to {} merged faces.".format(
                    patch_index + 1, len(matches)
                )
            )
        contributors[next(iter(matches))].append((patch_index, patch))
    return contributors


def validate_merged_area(
    source: Sequence[Patch],
    merged: Sequence[MergedFace],
    tolerance: float,
    *,
    sewed_area: Optional[float] = None,
) -> None:
    input_area = sum(patch.area for patch in source)
    output_area = sum(face.area for face in merged)
    perimeter = sum(
        edge_length(edge)
        for patch in source
        for edge in mapped_edges(patch.shape)
    )
    allowed = max(input_area * 1.0e-5, perimeter * tolerance * 2.0, tolerance * tolerance)
    delta = output_area - input_area
    sewing = "未记录" if sewed_area is None else f"{sewed_area:.12f}"
    print(
        f"[Z 面积] 求交后={input_area:.12f} 缝合后={sewing} "
        f"合并输出={output_area:.12f} 面积差={delta:+.9f} mm² "
        f"允许差={allowed:.9f} mm² 几何容差={tolerance:g} mm "
        f"相对阈值=1e-5 输入周长={perimeter:.9f} mm",
        flush=True,
    )
    if abs(delta) > allowed:
        raise RuntimeError(
            f"Face merging changed total area from {input_area:.17g} to "
            f"{output_area:.17g} mm²; delta={delta:+.9g} mm², "
            f"allowed={allowed:.9g} mm², tolerance={tolerance:g} mm."
        )


def merge_patches(
    patches: Sequence[Patch], tolerance: float
) -> Tuple[List[MergedFace], int]:
    unmerged = [
        make_merged_face(patch.shape, [patch], patch.area)
        for patch in patches
    ]
    if len(patches) < 2:
        print(f"[Z 面积] 求交后={sum(p.area for p in patches):.12f} mm²，面片不足两块，跳过合并", flush=True)
        return unmerged, 0

    # Sewing creates shared topology; unification removes only coplanar
    # internal edges, leaving point contacts and non-coplanar faces separate.
    sewing = BRepBuilderAPI_Sewing()
    sewing.SetTolerance(tolerance)
    for patch in patches:
        sewing.Add(patch.shape)
    sewing.Perform()
    sewed_shape = sewing.SewedShape()
    if sewed_shape is None or sewed_shape.IsNull():
        raise RuntimeError("Patch sewing returned a null shape.")
    shared_edges = sewing.NbContigousEdges()
    sewed_area = sum(surface_area(face) for face in mapped_faces(sewed_shape))
    print(f"[Z 面积] 求交后={sum(p.area for p in patches):.12f} mm² "
          f"缝合后={sewed_area:.12f} mm² 共享边={shared_edges}", flush=True)
    if not shared_edges:
        return unmerged, 0
    unifier = ShapeUpgrade_UnifySameDomain(
        sewed_shape, True, True, False
    )
    unifier.SetLinearTolerance(tolerance)
    unifier.SetAngularTolerance(1.0e-8)
    unifier.Build()
    unified_faces = mapped_faces(unifier.Shape())
    print(f"[Z 面积] OCC 共面合并后={sum(surface_area(face) for face in unified_faces):.12f} mm²",
          flush=True)
    if not unified_faces or len(unified_faces) > len(patches):
        raise RuntimeError("Same-domain face unification failed.")
    if len(unified_faces) == len(patches):
        return unmerged, shared_edges
    if any(
        not BRepCheck_Analyzer(face).IsValid() for face in unified_faces
    ):
        raise RuntimeError("Face unification produced an invalid face.")

    contributors = map_contributors(
        patches, sewing, unifier, unified_faces
    )
    indexed_result: List[Tuple[int, MergedFace]] = []
    for face, items in zip(unified_faces, contributors):
        if not items:
            raise RuntimeError("A merged face has no source patch.")
        items.sort(key=lambda item: item[0])
        source_patches = [item[1] for item in items]
        if len(source_patches) == 1:
            source = source_patches[0]
            merged = make_merged_face(
                source.shape, source_patches, source.area
            )
        else:
            merged = make_merged_face(face, source_patches)
        indexed_result.append((items[0][0], merged))
    indexed_result.sort(key=lambda item: item[0])
    result = [item[1] for item in indexed_result]
    validate_merged_area(patches, result, tolerance, sewed_area=sewed_area)
    return result, shared_edges


def collect_boundary_edges(faces: Sequence[MergedFace]) -> List[object]:
    # Internal coplanar edges are gone after unification. Mapping the final
    # faces therefore keeps only outer boundaries and hole boundaries.
    unique_edges = TopTools_IndexedMapOfShape()
    for face in faces:
        for edge in mapped_edges(face.shape):
            unique_edges.Add(edge)
    return [
        Edge(unique_edges.FindKey(index))
        for index in range(1, unique_edges.Size() + 1)
    ]


def make_face_model(faces: Sequence[object]):
    builder = BRep_Builder()
    model = TopoDS_Compound()
    builder.MakeCompound(model)
    for face in faces:
        builder.Add(model, face)
    return model


def edge_sample_points(edge, sample_count: int) -> List[object]:
    curve = BRepAdaptor_Curve(Edge(edge))
    distribution = GCPnts_UniformAbscissa(curve, sample_count)
    if distribution.IsDone() and distribution.NbPoints() >= 2:
        parameters = [
            distribution.Parameter(index)
            for index in range(1, distribution.NbPoints() + 1)
        ]
    else:
        first = curve.FirstParameter()
        last = curve.LastParameter()
        parameters = [
            first + (last - first) * index / (sample_count - 1)
            for index in range(sample_count)
        ]
    return [curve.Value(parameter) for parameter in parameters]


def point_is_on_face_model(point, face_model, tolerance: float) -> bool:
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    distance = BRepExtrema_DistShapeShape(vertex, face_model)
    return (
        distance.IsDone()
        and distance.NbSolution() > 0
        and distance.Value() <= tolerance
    )


def filter_edges_on_shape(
    edges: Sequence[object],
    shape_faces: Sequence[object],
    tolerance: float,
    sample_count: int,
    minimum_match_ratio: float = 0.8,
) -> Tuple[List[object], List[object]]:
    face_model = make_face_model(shape_faces)
    model_bounds = shape_bounds(face_model)
    kept: List[object] = []
    removed: List[object] = []
    for edge in edges:
        overlaps_model = bounds_overlap(
            shape_bounds(edge), model_bounds, tolerance
        )
        if not overlaps_model:
            kept.append(edge)
            continue
        sample_points = edge_sample_points(edge, sample_count)
        matching_samples = sum(
            point_is_on_face_model(point, face_model, tolerance)
            for point in sample_points
        )
        matched_fraction = matching_samples / len(sample_points)
        lies_on_model = matched_fraction >= minimum_match_ratio
        (removed if lies_on_model else kept).append(edge)
    return kept, removed


def validate_options(options: ExtractionOptions) -> None:
    if not isinstance(options, ExtractionOptions):
        raise TypeError("options must be an ExtractionOptions instance.")
    for name in (
        "sew_tolerance",
        "boolean_tolerance",
        "boundary_offset",
        "min_area",
        "shape_tolerance",
        "ocx_coordinate_scale",
    ):
        value = getattr(options, name)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError("{} must be a finite positive value.".format(name))
    if options.boundary_offset <= options.boolean_tolerance:
        raise ValueError("boundary_offset must exceed boolean_tolerance.")
    if not (
        math.isfinite(options.shape_match_ratio)
        and 0.0 < options.shape_match_ratio <= 1.0
    ):
        raise ValueError("shape_match_ratio must be greater than 0 and at most 1.")
    if (
        isinstance(options.edge_samples, bool)
        or not isinstance(options.edge_samples, int)
        or options.edge_samples < 3
    ):
        raise ValueError("edge_samples must be an integer of at least 3.")
    if (
        not isinstance(options.ocx_coordinate_unit, str)
        or not options.ocx_coordinate_unit.strip()
    ):
        raise ValueError("ocx_coordinate_unit must not be empty.")


def _input_path(path: Optional[Path], default_name: str) -> Path:
    candidate = Path(path) if path is not None else Path(__file__).parent / default_name
    return candidate.expanduser().resolve()


def prepare_extraction_context(
    reference: Optional[Path] = None,
    comparison: Optional[Path] = None,
    options: Optional[ExtractionOptions] = None,
) -> ExtractionContext:
    """Load the fixed IGES inputs and build reusable closed reference regions."""
    effective_options = options or ExtractionOptions()
    validate_options(effective_options)
    reference_path = _input_path(reference, DEFAULT_REFERENCE)
    comparison_path = _input_path(comparison, DEFAULT_SHAPE)
    if reference_path == comparison_path:
        raise ValueError("reference and comparison paths must be different.")

    shape_faces = mapped_faces(read_iges(comparison_path).OneShape())
    if not shape_faces:
        raise RuntimeError("Comparison IGES contains no faces.")
    reference_faces = mapped_faces(read_iges(reference_path).OneShape())
    if not reference_faces:
        raise RuntimeError("Reference IGES contains no faces.")
    regions, free_edges, multiple_edges = build_closed_regions(
        reference_faces, effective_options.sew_tolerance, reference_path
    )
    validate_disjoint_regions(regions, effective_options.boolean_tolerance)
    return ExtractionContext(
        reference_path=reference_path,
        comparison_path=comparison_path,
        reference_face_count=len(reference_faces),
        regions=regions,
        shape_faces=shape_faces,
        free_edge_count=free_edges,
        multiple_edge_count=multiple_edges,
        options=effective_options,
    )


def _target_faces(target_face) -> List[object]:
    if target_face is None:
        raise ValueError("target_face must not be None.")
    candidates = (
        [target_face]
        if hasattr(target_face, "ShapeType")
        else list(target_face)
    )
    if not candidates:
        raise ValueError("At least one target face is required.")

    faces: List[object] = []
    for index, candidate in enumerate(candidates, start=1):
        if (
            candidate is None
            or not hasattr(candidate, "ShapeType")
            or not hasattr(candidate, "IsNull")
            or candidate.IsNull()
            or candidate.ShapeType() != TopAbs_FACE
        ):
            raise ValueError("Target object #{} is not a valid face.".format(index))
        faces.append(Face(candidate))
    return faces


def edge_end_points(edge) -> Tuple[object, object]:
    curve = BRepAdaptor_Curve(Edge(edge))
    return curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())


def _ocx_tag(name: str) -> str:
    return "{{{}}}{}".format(OCX_NS, name)


def _local_name(tag) -> str:
    if not isinstance(tag, str):
        return ""
    if tag.startswith("{") and "}" in tag:
        return tag.split("}", 1)[1]
    return tag.split(":", 1)[-1]


def _append_ocx_point(
    parent: ET.Element,
    name: str,
    point,
    coordinate_scale: float,
    coordinate_unit: str,
) -> None:
    point_node = ET.SubElement(parent, _ocx_tag(name))
    coordinates = (point.X(), point.Y(), point.Z())
    for axis, value in zip(("X", "Y", "Z"), coordinates):
        ET.SubElement(
            point_node,
            _ocx_tag(axis),
            {
                "numericvalue": "{:.12g}".format(value * coordinate_scale),
                "unit": coordinate_unit,
            },
        )


def append_edges_to_panel(
    panel: ET.Element,
    edges: Sequence[object],
    *,
    coordinate_scale: float = DEFAULT_OCX_COORDINATE_SCALE,
    coordinate_unit: str = DEFAULT_OCX_UNIT,
    replace_existing: bool = True,
) -> ET.Element:
    """Append endpoint-only edge records below an unnamespaced watertight node."""
    if not isinstance(panel, ET.Element):
        raise TypeError("panel must be an xml.etree.ElementTree.Element.")
    if not math.isfinite(coordinate_scale) or coordinate_scale <= 0.0:
        raise ValueError("coordinate_scale must be a finite positive value.")
    if not isinstance(coordinate_unit, str) or not coordinate_unit.strip():
        raise ValueError("coordinate_unit must not be empty.")

    existing_nodes = [
        child for child in list(panel) if _local_name(child.tag) == "ocx:watertight"
    ]
    existing_line_count = 0
    if not replace_existing and existing_nodes:
        existing_line_count = len(
            existing_nodes[0].findall(_ocx_tag("Line3D"))
        )

    watertight = ET.Element("ocx:watertight")
    panel_id = panel.get("id")
    for index, edge in enumerate(edges, start=existing_line_count + 1):
        line_id = "watertight_edge_{}".format(index)
        if panel_id:
            line_id = "{}_{}".format(panel_id, line_id)
        line = ET.SubElement(
            watertight,
            _ocx_tag("Line3D"),
            {"id": line_id},
        )
        start_point, end_point = edge_end_points(edge)
        _append_ocx_point(
            line,
            "StartPoint",
            start_point,
            coordinate_scale,
            coordinate_unit,
        )
        _append_ocx_point(
            line,
            "EndPoint",
            end_point,
            coordinate_scale,
            coordinate_unit,
        )

    if not replace_existing and existing_nodes:
        existing = existing_nodes[0]
        for line in list(watertight):
            existing.append(line)
        existing.set("edgeCount", str(existing_line_count + len(edges)))
        return existing

    watertight.set("edgeCount", str(len(edges)))
    for existing in existing_nodes:
        panel.remove(existing)
    panel.append(watertight)
    return watertight


def extract_watertight_edges(
    target_face,
    panel: ET.Element,
    *,
    context: Optional[ExtractionContext] = None,
    reference: Optional[Path] = None,
    comparison: Optional[Path] = None,
    options: Optional[ExtractionOptions] = None,
    replace_existing: bool = True,
) -> ExtractionResult:
    """Filter external face boundaries and mutate ``panel`` in memory.

    ``target_face`` accepts one OCC face or an iterable of faces belonging to
    the same panel. The owning caller remains responsible for writing its
    ElementTree back to the target OCX file.
    """
    if context is not None and (
        reference is not None or comparison is not None or options is not None
    ):
        raise ValueError(
            "reference, comparison, and options must be omitted when context "
            "is supplied."
        )
    effective_options = (
        context.options if context is not None else options or ExtractionOptions()
    )
    validate_options(effective_options)
    if context is None:
        context = prepare_extraction_context(
            reference=reference,
            comparison=comparison,
            options=effective_options,
        )

    target_faces = _target_faces(target_face)
    source_patches = classify_target_faces(
        target_faces,
        context.regions,
        effective_options.boolean_tolerance,
        effective_options.boundary_offset,
        effective_options.min_area,
    )
    if source_patches:
        merged_faces, shared_edges = merge_patches(
            source_patches, effective_options.boolean_tolerance
        )
        all_boundary_edges = collect_boundary_edges(merged_faces)
        boundary_edges, removed_edges = filter_edges_on_shape(
            all_boundary_edges,
            context.shape_faces,
            effective_options.shape_tolerance,
            effective_options.edge_samples,
            effective_options.shape_match_ratio,
        )
    else:
        merged_faces = []
        shared_edges = 0
        all_boundary_edges = []
        boundary_edges = []
        removed_edges = []

    watertight_node = append_edges_to_panel(
        panel,
        boundary_edges,
        coordinate_scale=effective_options.ocx_coordinate_scale,
        coordinate_unit=effective_options.ocx_coordinate_unit,
        replace_existing=replace_existing,
    )
    return ExtractionResult(
        source_patches=source_patches,
        merged_faces=merged_faces,
        all_boundary_edges=all_boundary_edges,
        boundary_edges=boundary_edges,
        removed_edges=removed_edges,
        shared_edge_count=shared_edges,
        watertight_node=watertight_node,
    )
