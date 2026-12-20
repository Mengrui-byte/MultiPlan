#!/usr/bin/env python3
"""Print X coordinates of overlapping planar faces parallel to the YZ plane.

This version keeps the same public API and command-line behavior as
``find_overlapping_yz_planes.py``.  Candidate faces are sorted by their plane
X coordinate and matched through a tolerance window, so faces whose X values
cannot be close enough are never compared.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator, List, Sequence, Tuple

from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.GProp import GProp_GProps
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.Message import message
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopExp import topexp
from OCC.Core.TopTools import TopTools_IndexedMapOfShape
from OCC.Core.TopoDS import Face


DEFAULT_IGES_FILE = "WBT.igs"
DEFAULT_X_TOLERANCE = 1.0e-3
DEFAULT_ANGULAR_TOLERANCE = 1.0e-8
DEFAULT_AREA_TOLERANCE = 1.0e-6

Point3 = Tuple[float, float, float]
Bounds = Tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class YZPlaneFace:
    """A planar face whose normal is parallel to the X axis."""

    index: int
    face: object
    point: Point3
    normal: Point3
    bounds: Bounds

    @property
    def x(self) -> float:
        return self.point[0]


def parse_args(argv: Iterable[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Find positive-area overlaps between planar faces parallel to "
            "the YZ plane and print their X coordinates as a list."
        )
    )
    parser.add_argument(
        "iges_file",
        nargs="?",
        type=Path,
        default=Path(__file__).resolve().parent / DEFAULT_IGES_FILE,
        help="Input .igs/.iges file (default: WBT.igs beside this script).",
    )
    parser.add_argument(
        "--x-tolerance",
        type=float,
        default=DEFAULT_X_TOLERANCE,
        help=(
            "Maximum plane separation and Boolean fuzzy tolerance "
            "(default: %(default)g)."
        ),
    )
    parser.add_argument(
        "--angular-tolerance",
        type=float,
        default=DEFAULT_ANGULAR_TOLERANCE,
        help="Maximum normal-component error (default: %(default)g).",
    )
    parser.add_argument(
        "--area-tolerance",
        type=float,
        default=DEFAULT_AREA_TOLERANCE,
        help=(
            "Minimum common surface area required for an overlap "
            "(default: %(default)g)."
        ),
    )
    parser.add_argument(
        "--details",
        action="store_true",
        help="Write matching face pairs and common areas to stderr.",
    )
    return parser.parse_args(argv)


def validate_tolerances(
    x_tolerance: float, angular_tolerance: float, area_tolerance: float
) -> None:
    values = {
        "x_tolerance": x_tolerance,
        "angular_tolerance": angular_tolerance,
        "area_tolerance": area_tolerance,
    }
    for name, value in values.items():
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(
                "{} must be a finite number greater than or equal to 0.".format(name)
            )


def read_iges(path: Path) -> IGESControl_Reader:
    path = path.expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError("IGES file not found: {}".format(path))
    if path.suffix.lower() not in {".igs", ".iges"}:
        raise ValueError("Expected an .igs or .iges file: {}".format(path))

    messenger = message.DefaultMessenger()
    for index in range(messenger.Printers().Size(), 0, -1):
        messenger.RemovePrinter(messenger.Printers().Value(index))

    reader = IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError("Failed to read IGES file: {}".format(path))
    if reader.TransferRoots() <= 0 or reader.NbShapes() <= 0:
        raise RuntimeError("IGES file contains no transferable shapes: {}".format(path))
    return reader


def faces_in_shape(shape) -> Iterator[object]:
    faces = TopTools_IndexedMapOfShape()
    topexp.MapShapes(shape, TopAbs_FACE, faces)
    for index in range(1, faces.Size() + 1):
        yield Face(faces.FindKey(index))


def shape_bounds(shape) -> Bounds:
    box = Bnd_Box()
    brepbndlib.Add(shape, box)
    if box.IsVoid():
        raise RuntimeError("Cannot calculate a face bounding box.")
    return box.Get()


def surface_area(shape) -> float:
    properties = GProp_GProps()
    brepgprop.SurfaceProperties(shape, properties)
    return abs(properties.Mass())


def yz_plane_face(
    face: object, index: int, angular_tolerance: float
) -> YZPlaneFace | None:
    surface = BRepAdaptor_Surface(face, True)
    if surface.GetType() != GeomAbs_Plane:
        return None

    plane = surface.Plane()
    direction = plane.Axis().Direction()
    normal = (direction.X(), direction.Y(), direction.Z())
    if (
        abs(abs(normal[0]) - 1.0) > angular_tolerance
        or abs(normal[1]) > angular_tolerance
        or abs(normal[2]) > angular_tolerance
    ):
        return None

    location = plane.Location()
    return YZPlaneFace(
        index=index,
        face=face,
        point=(location.X(), location.Y(), location.Z()),
        normal=normal,
        bounds=shape_bounds(face),
    )


def iter_yz_plane_faces(
    reader: IGESControl_Reader, angular_tolerance: float
) -> Iterator[YZPlaneFace]:
    face_index = 0
    for root_index in range(1, reader.NbShapes() + 1):
        root_shape = reader.Shape(root_index)
        if root_shape.IsNull():
            continue
        for face in faces_in_shape(root_shape):
            face_index += 1
            candidate = yz_plane_face(face, face_index, angular_tolerance)
            if candidate is not None:
                yield candidate


def planes_are_coplanar(
    first: YZPlaneFace,
    second: YZPlaneFace,
    tolerance: float,
    angular_tolerance: float,
) -> bool:
    normal_dot = sum(a * b for a, b in zip(first.normal, second.normal))
    if abs(abs(normal_dot) - 1.0) > angular_tolerance:
        return False
    displacement = tuple(b - a for a, b in zip(first.point, second.point))
    plane_distance = abs(
        sum(component * normal for component, normal in zip(displacement, first.normal))
    )
    return plane_distance <= tolerance


def yz_bounds_may_overlap(
    first: Bounds, second: Bounds, tolerance: float
) -> bool:
    return not (
        first[4] < second[1] - tolerance
        or second[4] < first[1] - tolerance
        or first[5] < second[2] - tolerance
        or second[5] < first[2] - tolerance
    )


def common_surface_area(first: object, second: object, tolerance: float) -> float:
    operation = BRepAlgoAPI_Common(first, second)
    operation.SetNonDestructive(True)
    operation.SetFuzzyValue(tolerance)
    operation.SetRunParallel(False)
    operation.Build()
    if not operation.IsDone() or operation.HasErrors():
        raise RuntimeError("Open CASCADE failed to calculate a face intersection.")
    result = operation.Shape()
    return 0.0 if result is None or result.IsNull() else surface_area(result)


def merge_x_values(values: Sequence[float], tolerance: float) -> List[float]:
    if not values:
        return []
    groups: List[List[float]] = [[value] for value in sorted(values)]
    merged: List[List[float]] = [groups[0]]
    for group in groups[1:]:
        if group[0] - merged[-1][-1] <= tolerance:
            merged[-1].extend(group)
        else:
            merged.append(group)
    return [sum(group) / len(group) for group in merged]


def contains_x_coordinate(
    values: Sequence[float],
    coordinate: float,
    tolerance: float = DEFAULT_X_TOLERANCE,
) -> bool:
    """Return whether a model X coordinate matches any detected tank plane.

    IGES plane coordinates are clustered and averaged with ``x_tolerance``;
    downstream sections therefore need the same tolerance instead of exact
    float equality.
    """
    coordinate = float(coordinate)
    return any(abs(float(value) - coordinate) <= tolerance for value in values)


def iter_x_groups(
    candidates: Sequence[YZPlaneFace], x_tolerance: float
) -> Iterator[Tuple[YZPlaneFace, Sequence[YZPlaneFace]]]:
    """Yield each face with only the preceding faces close enough in X.

    The active group is a sliding X window rather than a fixed bucket.  This
    preserves the original pair condition exactly, including values near a
    bucket boundary and chained X coordinates.
    """
    ordered = sorted(candidates, key=lambda candidate: candidate.x)
    group_start = 0
    for current_index, current in enumerate(ordered):
        while group_start < current_index:
            if current.x - ordered[group_start].x <= x_tolerance:
                break
            group_start += 1
        yield current, ordered[group_start:current_index]


def find_overlapping_yz_plane_x_values(
    iges_file: str | Path,
    *,
    x_tolerance: float = DEFAULT_X_TOLERANCE,
    angular_tolerance: float = DEFAULT_ANGULAR_TOLERANCE,
    area_tolerance: float = DEFAULT_AREA_TOLERANCE,
    details: List[Tuple[int, int, float, float]] | None = None,
) -> List[float]:
    validate_tolerances(x_tolerance, angular_tolerance, area_tolerance)
    reader = read_iges(Path(iges_file))
    candidates = list(iter_yz_plane_faces(reader, angular_tolerance))
    overlap_x_values: List[float] = []

    for first, previous_faces in iter_x_groups(candidates, x_tolerance):
        for second in previous_faces:
            if not planes_are_coplanar(
                first, second, x_tolerance, angular_tolerance
            ):
                continue
            if not yz_bounds_may_overlap(first.bounds, second.bounds, x_tolerance):
                continue

            area = common_surface_area(first.face, second.face, x_tolerance)
            if area <= area_tolerance:
                continue
            x_value = (first.x + second.x) / 2.0
            overlap_x_values.append(x_value)
            if details is not None:
                details.append((second.index, first.index, x_value, area))

    return merge_x_values(overlap_x_values, x_tolerance)


def find_overlapping_yz_planes(
    iges_file: str | Path,
    x_tolerance: float = DEFAULT_X_TOLERANCE,
    angular_tolerance: float = DEFAULT_ANGULAR_TOLERANCE,
    area_tolerance: float = DEFAULT_AREA_TOLERANCE,
) -> List[float]:
    return find_overlapping_yz_plane_x_values(
        iges_file,
        x_tolerance=x_tolerance,
        angular_tolerance=angular_tolerance,
        area_tolerance=area_tolerance,
    )


def main(argv: Iterable[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        matches: List[Tuple[int, int, float, float]] | None = [] if args.details else None
        x_values = find_overlapping_yz_plane_x_values(
            args.iges_file,
            x_tolerance=args.x_tolerance,
            angular_tolerance=args.angular_tolerance,
            area_tolerance=args.area_tolerance,
            details=matches,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as error:
        print("Error: {}".format(error), file=sys.stderr)
        return 1

    if matches is not None:
        for first, second, x_value, area in matches:
            print(
                "faces {} and {}: x={:.15g}, common_area={:.15g}".format(
                    first, second, x_value, area
                ),
                file=sys.stderr,
            )
    print(x_values)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
