"""Filter ``dk2_sections`` records by the interval stored in ``yz_x``.

The input file is a JSON array.  A record is kept only when both ends of its
``yz_x`` interval are inside the inclusive interval ``[start, end]``.  The
module can be used as a library or as a command-line program.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import tempfile
from collections.abc import Sequence
from numbers import Real
from pathlib import Path
from typing import Any, List, Optional, Tuple, Union


PathLike = Union[str, os.PathLike]
DEFAULT_INPUT_PATH = Path(
    r"C:\Users\aa666aa666\Desktop\代码外发0719\code\data\stepinfo\dk2_sections.json"
)


def _normalise_bounds(start: Any, end: Any) -> Tuple[float, float]:
    """Convert and validate the requested bounds."""

    try:
        start_value = float(start)
        end_value = float(end)
    except (TypeError, ValueError) as exc:
        raise ValueError("start and end must be numeric values") from exc

    if not math.isfinite(start_value) or not math.isfinite(end_value):
        raise ValueError("start and end must be finite values")
    if start_value > end_value:
        raise ValueError("start must be less than or equal to end")
    return start_value, end_value


def _is_finite_number(value: Any) -> bool:
    """Return whether a JSON value can be used as a finite number."""

    # ``bool`` is a subclass of ``int`` but is not a valid coordinate.
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(
        float(value)
    )


def yz_x_is_within(yz_x: Any, start: Any, end: Any) -> bool:
    """Return whether a ``yz_x`` interval is fully contained in ``[start, end]``.

    ``yz_x`` is expected to contain exactly two numeric endpoints.  Endpoint
    order does not matter, so data generated with a reversed interval is still
    handled correctly.  Invalid or missing values return ``False`` and are
    therefore removed by :func:`filter_sections`.
    """

    start_value, end_value = _normalise_bounds(start, end)
    if (
        not isinstance(yz_x, Sequence)
        or isinstance(yz_x, (str, bytes, bytearray))
        or len(yz_x) != 2
        or not all(_is_finite_number(value) for value in yz_x)
    ):
        return False

    lower, upper = sorted(float(value) for value in yz_x)
    return start_value <= lower and upper <= end_value


def filter_sections(data: Any, start: Any, end: Any) -> List[dict]:
    """Return records whose complete ``yz_x`` interval is in the bounds.

    The original list and its records are not modified.  Records that are not
    objects or do not contain a valid two-number ``yz_x`` field are treated as
    outside the requested range and removed.
    """

    start_value, end_value = _normalise_bounds(start, end)
    if not isinstance(data, list):
        raise ValueError("the JSON root must be an array of records")

    filtered: List[dict] = []
    for record in data:
        if not isinstance(record, dict):
            continue
        if yz_x_is_within(record.get("yz_x"), start_value, end_value):
            filtered.append(record)
    return filtered


def _write_json_atomically(path: Path, data: Any) -> None:
    """Write JSON to *path* without leaving a partially written file."""

    parent = path.parent
    parent.mkdir(parents=True, exist_ok=True)
    temporary_name: Optional[str] = None
    descriptor, temporary_name = tempfile.mkstemp(
        prefix="." + path.name + ".",
        suffix=".tmp",
        dir=str(parent),
    )
    os.close(descriptor)
    try:
        with open(temporary_name, "w", encoding="utf-8", newline="\n") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2, allow_nan=False)
            handle.write("\n")
        os.replace(temporary_name, path)
        temporary_name = None
    finally:
        if temporary_name is not None:
            try:
                os.unlink(temporary_name)
            except FileNotFoundError:
                pass


def filter_yz_x_file(
    input_path: PathLike,
    start: Any,
    end: Any,
    output_path: Optional[PathLike] = None,
) -> int:
    """Filter a JSON file and return the number of removed records.

    If ``output_path`` is omitted, the input file is replaced in place.  Pass
    an output path to preserve the source file.
    """

    source = Path(input_path)
    with source.open("r", encoding="utf-8-sig") as handle:
        data = json.load(handle)

    filtered = filter_sections(data, start, end)
    destination = source if output_path is None else Path(output_path)
    _write_json_atomically(destination, filtered)
    return len(data) - len(filtered)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Remove records whose yz_x interval is not completely inside "
            "the inclusive [start, end] range."
        )
    )
    parser.add_argument(
        "input_path",
        nargs="?",
        default=str(DEFAULT_INPUT_PATH),
        help="source JSON path (defaults to the example dk2_sections.json path)",
    )
    parser.add_argument("start", type=float, help="lower bound of the retained range")
    parser.add_argument("end", type=float, help="upper bound of the retained range")
    parser.add_argument(
        "-o",
        "--output",
        dest="output_path",
        help="write the filtered JSON to this path instead of replacing the input",
    )
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        removed = filter_yz_x_file(
            args.input_path,
            args.start,
            args.end,
            args.output_path,
        )
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        parser.error(str(exc))

    destination = args.output_path or args.input_path
    print("Removed {} record(s); result written to {}".format(removed, destination))
    return 0


if __name__ == "__main__":
    main()
