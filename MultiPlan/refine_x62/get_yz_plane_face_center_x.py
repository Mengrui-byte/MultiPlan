#!/usr/bin/env python3
"""Output the center-point X coordinate of every face parallel to the YZ plane."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopExp import topexp
from OCC.Core.TopTools import TopTools_IndexedMapOfShape
from OCC.Core.TopoDS import Face


DEFAULT_ANGULAR_TOLERANCE = 1.0e-8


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
        raise RuntimeError("IGES file contains no transferable shapes: {}".format(path))
    return reader


def faces_in_shape(shape):
    faces = TopTools_IndexedMapOfShape()
    topexp.MapShapes(shape, TopAbs_FACE, faces)
    for index in range(1, faces.Size() + 1):
        yield Face(faces.FindKey(index))


def is_yz_parallel_face(face, angular_tolerance: float) -> bool:
    surface = BRepAdaptor_Surface(face, True)
    if surface.GetType() != GeomAbs_Plane:
        return False

    direction = surface.Plane().Axis().Direction()
    normal = (direction.X(), direction.Y(), direction.Z())
    return (
        abs(abs(normal[0]) - 1.0) <= angular_tolerance
        and abs(normal[1]) <= angular_tolerance
        and abs(normal[2]) <= angular_tolerance
    )


def face_center(face) -> tuple[float, float, float]:
    properties = GProp_GProps()
    brepgprop.SurfaceProperties(face, properties)
    center = properties.CentreOfMass()
    return center.X(), center.Y(), center.Z()


def get_yz_plane_face_centers(
    iges_file: str | Path,
    angular_tolerance: float = DEFAULT_ANGULAR_TOLERANCE,
) -> list[tuple[int, float, float, float]]:
    """Return ``(face_index, center_x, center_y, center_z)`` for each YZ face."""
    if angular_tolerance < 0.0:
        raise ValueError("angular_tolerance must be non-negative")

    reader = read_iges(Path(iges_file))
    result: list[tuple[int, float, float, float]] = []
    face_index = 0

    for root_index in range(1, reader.NbShapes() + 1):
        root_shape = reader.Shape(root_index)
        if root_shape.IsNull():
            continue
        for face in faces_in_shape(root_shape):
            face_index += 1
            if not is_yz_parallel_face(face, angular_tolerance):
                continue
            center_x, center_y, center_z = face_center(face)
            result.append((face_index, center_x, center_y, center_z))

    return result


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="输出 IGES 文件中每个 YZ 平行面的面积重心坐标。"
    )
    parser.add_argument("iges_file", type=Path, help="输入的 .igs 或 .iges 文件")
    parser.add_argument(
        "--angular-tolerance",
        type=float,
        default=DEFAULT_ANGULAR_TOLERANCE,
        help="法向量平行于 X 轴的角度分量容差，默认 %(default)g",
    )
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        centers = get_yz_plane_face_centers(
            args.iges_file, angular_tolerance=args.angular_tolerance
        )
    except (FileNotFoundError, ValueError, RuntimeError) as error:
        print("Error: {}".format(error), file=sys.stderr)
        return 1

    for face_index, center_x, center_y, center_z in centers:
        print(
            "face {}: center=({:.15g}, {:.15g}, {:.15g}), x={:.15g}".format(
                face_index, center_x, center_y, center_z, center_x
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())