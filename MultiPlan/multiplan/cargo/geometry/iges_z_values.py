import argparse
import os
from typing import Callable, List, Tuple

try:
    from OCC.Core.Bnd import Bnd_Box  # type: ignore[reportMissingImports]
    from OCC.Core.gp import gp_Dir, gp_Lin, gp_Pnt  # type: ignore[reportMissingImports]
    from OCC.Core.IFSelect import IFSelect_RetDone  # type: ignore[reportMissingImports]
    from OCC.Core.IGESControl import IGESControl_Reader  # type: ignore[reportMissingImports]
    from OCC.Core.IntCurvesFace import IntCurvesFace_ShapeIntersector  # type: ignore[reportMissingImports]

    try:
        from OCC.Core.BRepBndLib import brepbndlib  # type: ignore[reportMissingImports]

        def add_shape_to_box(shape, box):
            brepbndlib.Add(shape, box)

    except ImportError:
        from OCC.Core.BRepBndLib import brepbndlib_Add  # type: ignore[reportMissingImports]

        def add_shape_to_box(shape, box):
            brepbndlib_Add(shape, box)

    OCC_IMPORT_ERROR = None
except ImportError as exc:
    OCC_IMPORT_ERROR = exc


def require_occ() -> None:
    if OCC_IMPORT_ERROR is None:
        return

    raise RuntimeError(
        "pythonocc-core is not installed in the current Python environment. "
        "Install it first, for example: conda install -c conda-forge pythonocc-core"
    ) from OCC_IMPORT_ERROR


def read_iges_shape(igs_path: str):
    require_occ()

    if not os.path.isfile(igs_path):
        raise FileNotFoundError("IGS/IGES file does not exist: {}".format(igs_path))

    reader = IGESControl_Reader()
    status = reader.ReadFile(igs_path)
    if status != IFSelect_RetDone:
        raise RuntimeError("Failed to read IGES file: {}".format(igs_path))

    reader.TransferRoots()
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError("No usable geometry found in IGES file")

    return shape


def get_bbox(shape) -> Tuple[float, float, float, float, float, float]:
    box = Bnd_Box()
    add_shape_to_box(shape, box)
    return box.Get()


def unique_sorted(values: List[float], tol: float) -> List[float]:
    values = sorted(values)
    result = []
    for value in values:
        if not result or abs(value - result[-1]) > tol:
            result.append(value)
    return result


def make_igs_z_values_func(
    igs_path: str,
    tol: float = 1e-7,
) -> Callable[[float, float], List[float]]:
    shape = read_iges_shape(igs_path)
    _xmin, _ymin, zmin, _xmax, _ymax, zmax = get_bbox(shape)

    z_span = max(zmax - zmin, 1.0)
    margin = z_span + 10.0
    z_start = zmin - margin
    z_end = zmax + margin
    z_length = z_end - z_start
    unique_tol = max(tol * 10.0, 1e-9)

    intersector = IntCurvesFace_ShapeIntersector()
    intersector.Load(shape, tol)

    def get_z_values(x: float, y: float) -> List[float]:
        line = gp_Lin(gp_Pnt(x, y, z_start), gp_Dir(0.0, 0.0, 1.0))
        intersector.Perform(line, 0.0, z_length)

        z_values = []
        for index in range(1, intersector.NbPnt() + 1):
            point = intersector.Pnt(index)
            z_values.append(point.Z())

        return unique_sorted(z_values, tol=unique_tol)

    return get_z_values


def get_z_values_from_igs(
    igs_path: str,
    x: float,
    y: float,
    tol: float = 1e-7,
) -> List[float]:
    get_z_values = make_igs_z_values_func(igs_path, tol=tol)
    return get_z_values(x, y)


def parse_float(prompt: str) -> float:
    while True:
        text = input(prompt).strip()
        try:
            return float(text)
        except ValueError:
            print("Please enter a number.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read an IGS/IGES shell and print vertical intersection z values."
    )
    parser.add_argument("igs_path", nargs="?", help="IGS/IGES file path")
    parser.add_argument("x", nargs="?", type=float, help="query x coordinate")
    parser.add_argument("y", nargs="?", type=float, help="query y coordinate")
    parser.add_argument("--tol", type=float, default=1e-7, help="intersection tolerance")
    return parser.parse_args()


def complete_missing_args(args: argparse.Namespace) -> argparse.Namespace:
    if not args.igs_path:
        args.igs_path = input("IGS/IGES file path: ").strip().strip('"').strip("'")
    if args.x is None:
        args.x = parse_float("x: ")
    if args.y is None:
        args.y = parse_float("y: ")
    return args


def print_z_values(z_values: List[float]) -> None:
    if not z_values:
        print("No intersection z value found at this x,y position.")
        return

    if len(z_values) == 1:
        print("z = {:.12g}".format(z_values[0]))
        return

    print("Found multiple z values:")
    for index, z in enumerate(z_values, start=1):
        print("{}. z = {:.12g}".format(index, z))


def main() -> None:
    args = complete_missing_args(parse_args())
    try:
        z_values = get_z_values_from_igs(args.igs_path, args.x, args.y, args.tol)
    except Exception as exc:
        print("Error: {}".format(exc))
        return

    print_z_values(z_values)


if __name__ == "__main__":
    main()
