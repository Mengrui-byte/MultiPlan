#!/usr/bin/env python3
"""Extract, merge, and export internal planar faces and their boundary edges."""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import dataclass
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


DEFAULT_REFERENCE = "WBT2.igs"
DEFAULT_TARGET = "6_finez.igs"
DEFAULT_SHAPE = "shape_2.igs"
Bounds = Tuple[float, float, float, float, float, float]
Point3 = Tuple[float, float, float]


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


def parse_args() -> argparse.Namespace:
    base = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(
        description=(
            "Extract and merge planar target-face areas inside closed "
            "reference regions, then remove boundary edges lying on a "
            "comparison shape before export."
        )
    )
    parser.add_argument(
        "reference", nargs="?", type=Path, default=base / DEFAULT_REFERENCE
    )
    parser.add_argument(
        "target", nargs="?", type=Path, default=base / DEFAULT_TARGET
    )
    parser.add_argument(
        "shape", nargs="?", type=Path, default=base / DEFAULT_SHAPE
    )
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--edge-output", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--sew-tolerance", type=float, default=0.001)
    parser.add_argument("--boolean-tolerance", type=float, default=0.001)
    parser.add_argument("--boundary-offset", type=float, default=0.01)
    parser.add_argument("--min-area", type=float, default=0.0001)
    parser.add_argument(
        "--shape-tolerance",
        type=float,
        default=70,
        help=(
            "maximum point-to-face distance for a sampled point to match "
            "shape.igs"
        ),
    )
    parser.add_argument(
        "--shape-match-ratio",
        type=float,
        default=0.4,
        help=(
            "minimum fraction of sampled edge points that must match "
            "shape.igs (default: 0.8)"
        ),
    )
    parser.add_argument(
        "--edge-samples",
        type=int,
        default=10,
        help="number of equal-length samples used to test each edge",
    )
    return parser.parse_args()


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


def build_closed_regions(
    reference_faces: Sequence[object], tolerance: float
) -> Tuple[List[ClosedRegion], int, int]:
    sewing = BRepBuilderAPI_Sewing()
    sewing.SetTolerance(tolerance)
    for face in reference_faces:
        sewing.Add(face)
    sewing.Perform()
    free_edges = sewing.NbFreeEdges()
    multiple_edges = sewing.NbMultipleEdges()
    if free_edges or multiple_edges:
        raise RuntimeError(
            "Reference topology is not closed/manifold: free edges={}, "
            "multiple edges={}.".format(free_edges, multiple_edges)
        )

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
) -> None:
    input_area = sum(patch.area for patch in source)
    output_area = sum(face.area for face in merged)
    perimeter = sum(
        edge_length(edge)
        for patch in source
        for edge in mapped_edges(patch.shape)
    )
    allowed = max(
        input_area * 1.0e-7,
        perimeter * tolerance * 2.0,
        tolerance * tolerance,
    )
    if abs(output_area - input_area) > allowed:
        raise RuntimeError(
            "Face merging changed total area from {:.17g} to {:.17g}.".format(
                input_area, output_area
            )
        )


def merge_patches(
    patches: Sequence[Patch], tolerance: float
) -> Tuple[List[MergedFace], int]:
    unmerged = [
        make_merged_face(patch.shape, [patch], patch.area)
        for patch in patches
    ]
    if len(patches) < 2:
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
    if not shared_edges:
        return unmerged, 0

    unifier = ShapeUpgrade_UnifySameDomain(
        sewed_shape, True, True, False
    )
    unifier.SetLinearTolerance(tolerance)
    unifier.SetAngularTolerance(1.0e-8)
    unifier.Build()
    unified_faces = mapped_faces(unifier.Shape())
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
    validate_merged_area(patches, result, tolerance)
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


def write_iges(path: Path, shapes: Sequence[object], kind: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = IGESControl_Writer("MM", 0)
    for index, shape in enumerate(shapes, start=1):
        if not writer.AddShape(shape):
            raise RuntimeError(
                "Failed to add {} #{} to IGES writer.".format(kind, index)
            )
    if not writer.Write(str(path)):
        raise RuntimeError("Failed to write output IGES: {}".format(path))


def write_report(path: Path, faces: Sequence[MergedFace]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "output_face",
                "source_faces",
                "closed_regions",
                "source_patches",
                "source_patch_count",
                "area",
                "methods",
            ]
        )
        for index, face in enumerate(faces, start=1):
            writer.writerow(
                [
                    index,
                    ";".join(str(item) for item in face.source_faces),
                    ";".join(str(item) for item in face.regions),
                    ";".join(
                        "{}:{}:{}".format(*patch)
                        for patch in face.source_patches
                    ),
                    len(face.source_patches),
                    "{:.9f}".format(face.area),
                    ";".join(face.methods),
                ]
            )


def validate_options(args: argparse.Namespace) -> None:
    for name in (
        "sew_tolerance",
        "boolean_tolerance",
        "boundary_offset",
        "min_area",
        "shape_tolerance",
    ):
        if getattr(args, name) <= 0.0:
            raise ValueError(
                "--{} must be positive.".format(name.replace("_", "-"))
            )
    if args.boundary_offset <= args.boolean_tolerance:
        raise ValueError("--boundary-offset must exceed --boolean-tolerance.")
    if not 0.0 < args.shape_match_ratio <= 1.0:
        raise ValueError(
            "--shape-match-ratio must be greater than 0 and at most 1."
        )
    if args.edge_samples < 3:
        raise ValueError("--edge-samples must be at least 3.")


def main() -> int:
    args = parse_args()
    try:
        validate_options(args)
        reference = args.reference.expanduser().resolve()
        target = args.target.expanduser().resolve()
        comparison = args.shape.expanduser().resolve()
        face_output = (
            args.output.expanduser().resolve()
            if args.output
            else target.with_name(target.stem + "_non_watertight.igs")
        )
        edge_output = (
            args.edge_output.expanduser().resolve()
            if args.edge_output
            else target.with_name(target.stem + "_non_watertight_edges.igs")
        )
        report = (
            args.report.expanduser().resolve()
            if args.report
            else target.with_name(target.stem + "_non_watertight.csv")
        )
        paths = {
            reference,
            target,
            comparison,
            face_output,
            edge_output,
            report,
        }
        if len(paths) != 6:
            raise ValueError("All input and output paths must be different.")

        shape_faces = mapped_faces(read_iges(comparison).OneShape())
        if not shape_faces:
            raise RuntimeError("Comparison IGES contains no faces.")
        reference_faces = mapped_faces(read_iges(reference).OneShape())
        if not reference_faces:
            raise RuntimeError("Reference IGES contains no faces.")
        regions, free_edges, multiple_edges = build_closed_regions(
            reference_faces, args.sew_tolerance
        )
        validate_disjoint_regions(regions, args.boolean_tolerance)
        print(
            "Reference: {} faces -> {} closed regions "
            "(free edges={}, multiple edges={})".format(
                len(reference_faces),
                len(regions),
                free_edges,
                multiple_edges,
            )
        )

        target_faces = mapped_faces(read_iges(target).OneShape())
        if not target_faces:
            raise RuntimeError("Target IGES contains no faces.")
        source_patches = classify_target_faces(
            target_faces,
            regions,
            args.boolean_tolerance,
            args.boundary_offset,
            args.min_area,
        )
        if not source_patches:
            write_report(report, [])
            print("No strictly internal non-watertight regions were found.")
            print("CSV report: {}".format(report))
            return 0

        merged_faces, shared_edges = merge_patches(
            source_patches, args.boolean_tolerance
        )
        all_boundary_edges = collect_boundary_edges(merged_faces)
        boundary_edges, removed_edges = filter_edges_on_shape(
            all_boundary_edges,
            shape_faces,
            args.shape_tolerance,
            args.edge_samples,
            args.shape_match_ratio,
        )
        write_iges(
            face_output,
            [face.shape for face in merged_faces],
            "merged face",
        )
        write_iges(edge_output, boundary_edges, "boundary edge")
        write_report(report, merged_faces)

        print(
            "Target: {} faces; patches: {} -> merged faces: {} "
            "(shared edges={})".format(
                len(target_faces),
                len(source_patches),
                len(merged_faces),
                shared_edges,
            )
        )
        print(
            "Comparison shape: {} faces; tolerance={:.9g}; samples={}; "
            "minimum match={:.1%}".format(
                len(shape_faces),
                args.shape_tolerance,
                args.edge_samples,
                args.shape_match_ratio,
            )
        )
        for index, face in enumerate(merged_faces, start=1):
            print(
                "  Face #{:>2}: sources={}, regions={}, patches={}, "
                "area={:.6f}".format(
                    index,
                    ",".join(str(item) for item in face.source_faces),
                    ",".join(str(item) for item in face.regions),
                    len(face.source_patches),
                    face.area,
                )
            )
        print(
            "Boundary edges: {} total -> {} output "
            "({} removed on comparison shape)".format(
                len(all_boundary_edges),
                len(boundary_edges),
                len(removed_edges),
            )
        )
        print("Face IGES: {}".format(face_output))
        print("Boundary-edge IGES: {}".format(edge_output))
        print("CSV report: {}".format(report))
        return 0
    except (OSError, ValueError, RuntimeError) as error:
        print("Error: {}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
