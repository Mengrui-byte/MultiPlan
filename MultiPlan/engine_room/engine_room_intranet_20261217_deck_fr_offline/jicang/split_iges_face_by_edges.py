#!/usr/bin/env python3
"""Split the single face in B.igs with the edges in A.igs.

Every resulting sub-face is written as an individual IGES file.  The cutting
edges must lie on the face's supporting surface; edges crossing the face
boundary or forming closed loops inside the face can create separate faces.

Example
-------
python split_iges_face_by_edges.py --edges rounded.igs --face section_faces_test.igs --output-dir split_faces
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Iterator, Sequence

from OCC.Core.BOPAlgo import BOPAlgo_Splitter
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopoDS import TopoDS_Edge, TopoDS_Face, TopoDS_Shape, topods
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCC.Core.TopExp import TopExp_Explorer


def explore(shape: TopoDS_Shape, shape_type: int) -> Iterator[TopoDS_Shape]:
    explorer = TopExp_Explorer(shape, shape_type)
    while explorer.More():
        yield explorer.Current()
        explorer.Next()


def read_iges(path: Path) -> TopoDS_Shape:
    if not path.is_file():
        raise FileNotFoundError(f"Input file does not exist: {path}")
    reader = IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"Could not read IGES file: {path}")
    if reader.TransferRoots() == 0:
        raise RuntimeError(f"IGES file contains no transferable geometry: {path}")
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError(f"IGES transfer produced an empty shape: {path}")
    return shape


def get_cutting_edges(shape: TopoDS_Shape) -> list[TopoDS_Edge]:
    edges = [topods.Edge(item) for item in explore(shape, TopAbs_EDGE)]
    if not edges:
        raise ValueError("A.igs contains no edge objects.")
    return edges


def get_single_face(shape: TopoDS_Shape) -> TopoDS_Face:
    faces = [topods.Face(item) for item in explore(shape, TopAbs_FACE)]
    if len(faces) != 1:
        raise ValueError(f"B.igs must contain exactly one face; found {len(faces)}.")
    return faces[0]


def split_face(face: TopoDS_Face, edges: Sequence[TopoDS_Edge]) -> list[TopoDS_Face]:
    """Use the OCC Boolean splitter to partition ``face`` by ``edges``."""
    splitter = BOPAlgo_Splitter()
    splitter.SetNonDestructive(True)
    splitter.SetFuzzyValue(0.001)
    splitter.AddArgument(face)
    for edge in edges:
        splitter.AddTool(edge)
    splitter.Perform()
    if splitter.HasErrors():
        raise RuntimeError("OCC could not split the face; verify that cutting edges lie on the face.")

    result = splitter.Shape()
    if result.IsNull():
        raise RuntimeError("OCC splitting returned an empty shape.")
    subfaces = [topods.Face(item) for item in explore(result, TopAbs_FACE)]
    if not subfaces:
        raise RuntimeError("OCC splitting returned no faces.")
    invalid = [index for index, subface in enumerate(subfaces, start=1) if not BRepCheck_Analyzer(subface).IsValid()]
    if invalid:
        raise RuntimeError(f"OCC generated invalid sub-face(s): {invalid}")
    return subfaces


def write_iges(face: TopoDS_Face, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer = IGESControl_Writer("MM", 0)
    writer.AddShape(face)
    if writer.Write(str(output_path)) != 1:
        raise RuntimeError(f"Could not write IGES file: {output_path}")


def write_subfaces(subfaces: Sequence[TopoDS_Face], output_dir: Path, prefix: str) -> list[Path]:
    paths: list[Path] = []
    for index, subface in enumerate(subfaces, start=1):
        output_path = output_dir / f"{prefix}_{index:03d}.igs"
        write_iges(subface, output_path)
        paths.append(output_path)
    return paths


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Split the one face in B.igs using edges from A.igs.")
    parser.add_argument("--edges", type=Path, default=Path("A.igs"), help="IGES file containing cutting edges (default: A.igs)")
    parser.add_argument("--face", type=Path, default=Path("B.igs"), help="IGES file containing exactly one face (default: B.igs)")
    parser.add_argument("--output-dir", type=Path, default=Path("split_faces"), help="directory for one IGES file per sub-face")
    parser.add_argument("--prefix", default="face", help="output file prefix (default: face)")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        edges = get_cutting_edges(read_iges(args.edges))
        face = get_single_face(read_iges(args.face))
        subfaces = split_face(face, edges)
        output_paths = write_subfaces(subfaces, args.output_dir, args.prefix)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1

    print(f"Wrote {len(output_paths)} sub-face IGES file(s):")
    for path in output_paths:
        print(path.resolve())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
