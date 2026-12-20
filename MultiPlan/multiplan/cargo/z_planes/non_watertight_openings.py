#!/usr/bin/env python3
"""Write fixed obround OCX openings for occupied non-watertight grid cells."""

from __future__ import annotations

import math
import uuid
import xml.etree.ElementTree as ET
from collections.abc import MutableMapping
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
)
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.gp import gp_Pnt


OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
DEFAULT_COORDINATE_SCALE = 0.001
DEFAULT_COORDINATE_UNIT = "Um"
OPENING_WIDTH_MM = 800.0
OPENING_HEIGHT_MM = 500.0
OPENING_RADIUS_MM = OPENING_HEIGHT_MM / 2.0
OPENING_HALF_STRAIGHT_MM = (OPENING_WIDTH_MM - OPENING_HEIGHT_MM) / 2.0

ET.register_namespace("ocx", OCX_NS)

Bounds = Tuple[float, float, float, float, float, float]
Point3 = Tuple[float, float, float]


@dataclass(frozen=True)
class GridOpening:
    """One occupied XY grid cell whose center receives an opening."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z: float


@dataclass
class CutByWriteResult:
    """Summary returned to the caller after mutating the OCX tree in memory."""

    openings: List[GridOpening]
    cutby_nodes: List[ET.Element]
    next_id: int


class _IdAllocator:
    def __init__(self, start_id: int) -> None:
        if isinstance(start_id, bool) or not isinstance(start_id, int):
            raise TypeError("start_id must be an integer.")
        if start_id < 1:
            raise ValueError("start_id must be positive.")
        self._next_id = start_id

    def take(self) -> int:
        value = self._next_id
        self._next_id += 1
        return value

    @property
    def next_id(self) -> int:
        return self._next_id


def _ocx_tag(name: str) -> str:
    return "{{{}}}{}".format(OCX_NS, name)


def _local_name(tag) -> str:
    if not isinstance(tag, str):
        return ""
    if tag.startswith("{") and "}" in tag:
        return tag.split("}", 1)[1]
    return tag.split(":", 1)[-1]


def _number_text(value: float) -> str:
    value = 0.0 if abs(value) < 5.0e-13 else value
    return "{:.12g}".format(value)


def _guid() -> str:
    return str(uuid.uuid4()).upper()


def next_available_ocx_id(root: ET.Element, minimum: int = 1) -> int:
    """Return an unused numeric suffix for OCX id attributes."""
    if not isinstance(root, ET.Element):
        raise TypeError("root must be an xml.etree.ElementTree.Element.")
    if isinstance(minimum, bool) or not isinstance(minimum, int):
        raise TypeError("minimum must be an integer.")
    if minimum < 1:
        raise ValueError("minimum must be positive.")

    next_id = minimum
    prefix = "nplcid"
    for element in root.iter():
        value = element.get("id")
        if not value:
            continue
        numeric_part = value[len(prefix):] if value.startswith(prefix) else value
        if numeric_part.isdigit():
            next_id = max(next_id, int(numeric_part) + 1)
    return next_id


def _normalized_breakpoints(
    values: Sequence[float], axis: str, tolerance: float
) -> List[float]:
    if values is None or isinstance(values, (str, bytes)):
        raise TypeError("{}_list must be a numeric sequence.".format(axis))

    numbers: List[float] = []
    for index, value in enumerate(values):
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                "{}_list[{}] is not numeric.".format(axis, index)
            ) from exc
        if not math.isfinite(number):
            raise ValueError(
                "{}_list[{}] must be finite.".format(axis, index)
            )
        numbers.append(number)

    numbers.sort()
    unique: List[float] = []
    for number in numbers:
        if not unique or number - unique[-1] > tolerance:
            unique.append(number)

    if len(unique) < 2:
        raise ValueError(
            "{}_list must contain at least two distinct values.".format(axis)
        )
    return unique


def _shape_bounds(shape) -> Bounds:
    box = Bnd_Box()
    brepbndlib.Add(shape, box)
    if box.IsVoid():
        raise RuntimeError("A non-watertight region has no finite bounds.")
    return box.Get()


def _surface_area(shape) -> float:
    if shape is None or shape.IsNull():
        return 0.0
    properties = GProp_GProps()
    brepgprop.SurfaceProperties(shape, properties)
    return abs(properties.Mass())


def _rectangle_face(
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    z: float,
):
    polygon = BRepBuilderAPI_MakePolygon()
    polygon.Add(gp_Pnt(x_min, y_min, z))
    polygon.Add(gp_Pnt(x_max, y_min, z))
    polygon.Add(gp_Pnt(x_max, y_max, z))
    polygon.Add(gp_Pnt(x_min, y_max, z))
    polygon.Close()
    if not polygon.IsDone():
        raise RuntimeError("Failed to construct an XY grid-cell wire.")

    face_builder = BRepBuilderAPI_MakeFace(polygon.Wire())
    if not face_builder.IsDone():
        raise RuntimeError("Failed to construct an XY grid-cell face.")
    return face_builder.Face()


def _bounds_overlap_xy(
    bounds: Bounds,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> bool:
    return not (
        bounds[3] <= x_min
        or bounds[0] >= x_max
        or bounds[4] <= y_min
        or bounds[1] >= y_max
    )


def _has_positive_common_area(
    region_shape,
    rectangle_shape,
    boolean_tolerance: float,
    min_overlap_area: float,
) -> bool:
    operation = BRepAlgoAPI_Common(region_shape, rectangle_shape)
    if hasattr(operation, "SetNonDestructive"):
        operation.SetNonDestructive(True)
    operation.SetFuzzyValue(boolean_tolerance)
    operation.SetRunParallel(False)
    operation.Build()
    if not operation.IsDone() or operation.HasErrors():
        raise RuntimeError(
            "Failed to intersect a non-watertight region with an XY grid cell."
        )
    return _surface_area(operation.Shape()) >= min_overlap_area


def _non_watertight_region_shapes(
    extraction_result,
) -> List[Tuple[object, Bounds, float]]:
    # Integration contract: merged_faces are the final non-watertight patches
    # produced by extract_non_watertight_facesv4.
    merged_faces = getattr(extraction_result, "merged_faces", None)
    if merged_faces is None:
        raise TypeError(
            "extraction_result must expose the merged_faces returned by "
            "extract_watertight_edges()."
        )

    regions: List[Tuple[object, Bounds, float]] = []
    for index, merged_face in enumerate(merged_faces, start=1):
        shape = getattr(merged_face, "shape", None)
        if shape is None or not hasattr(shape, "IsNull") or shape.IsNull():
            raise ValueError(
                "merged_faces[{}] has no valid OCC shape.".format(index - 1)
            )
        surface = BRepAdaptor_Surface(shape, True)
        if surface.GetType() != GeomAbs_Plane:
            raise ValueError(
                "merged_faces[{}] is not planar.".format(index - 1)
            )
        plane = surface.Plane()
        normal = plane.Axis().Direction()
        if abs(normal.X()) > 1.0e-8 or abs(normal.Y()) > 1.0e-8:
            raise ValueError(
                "merged_faces[{}] is not parallel to the XY plane.".format(
                    index - 1
                )
            )
        bounds = _shape_bounds(shape)
        regions.append((shape, bounds, plane.Location().Z()))
    return regions


def _occupied_cells(
    extraction_result,
    x_values: Sequence[float],
    y_values: Sequence[float],
    boolean_tolerance: float,
    min_overlap_area: float,
) -> List[GridOpening]:
    regions = _non_watertight_region_shapes(extraction_result)
    if not regions:
        return []

    z_values = [region[2] for region in regions]
    panel_z = z_values[0]
    if max(abs(value - panel_z) for value in z_values) > boolean_tolerance:
        raise ValueError("Merged regions for one panel do not share one Z plane.")

    occupied: List[GridOpening] = []
    for x_min, x_max in zip(x_values, x_values[1:]):
        for y_min, y_max in zip(y_values, y_values[1:]):
            for region_shape, bounds, region_z in regions:
                if not _bounds_overlap_xy(
                    bounds, x_min, x_max, y_min, y_max
                ):
                    continue
                rectangle = _rectangle_face(
                    x_min, x_max, y_min, y_max, region_z
                )
                if _has_positive_common_area(
                    region_shape,
                    rectangle,
                    boolean_tolerance,
                    min_overlap_area,
                ):
                    occupied.append(
                        GridOpening(x_min, x_max, y_min, y_max, panel_z)
                    )
                    break
    return occupied


def _reference_location(refplane: ET.Element):
    location = refplane.find(_ocx_tag("ReferenceLocation"))
    if location is None:
        return None
    try:
        value = float(location.get("numericvalue"))
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _get_or_create_refplane(
    container: ET.Element,
    axis: str,
    coordinate: float,
    coordinate_scale: float,
    coordinate_tolerance: float,
    coordinate_unit: str,
    ref_dict: MutableMapping[str, str],
    allocator: _IdAllocator,
) -> str:
    location_value = coordinate * coordinate_scale
    location_tolerance = max(
        abs(coordinate_tolerance * coordinate_scale), 1.0e-12
    )
    for refplane in container.findall(_ocx_tag("RefPlane")):
        ref_id = refplane.get("id")
        location = _reference_location(refplane)
        if (
            ref_id
            and location is not None
            and abs(location - location_value) <= location_tolerance
        ):
            name = refplane.get("name")
            if name:
                ref_dict[name] = ref_id
            return ref_id

    location_text = str(float(location_value))
    ref_name = axis.upper() + location_text
    known_ref_id = ref_dict.get(ref_name)
    if known_ref_id:
        return known_ref_id

    ref_id = "nplcid{}".format(allocator.take())
    refplane = ET.SubElement(
        container,
        _ocx_tag("RefPlane"),
        {"id": ref_id, "name": ref_name},
    )
    ET.SubElement(
        refplane,
        _ocx_tag("ReferenceLocation"),
        {
            "numericvalue": location_text,
            "unit": coordinate_unit,
        },
    )
    ref_dict[ref_name] = ref_id
    return ref_id


def _append_point(
    parent: ET.Element,
    name: str,
    point: Point3,
    coordinate_scale: float,
    coordinate_unit: str,
) -> None:
    point_node = ET.SubElement(parent, _ocx_tag(name))
    for axis, coordinate in zip(("X", "Y", "Z"), point):
        ET.SubElement(
            point_node,
            _ocx_tag(axis),
            {
                "numericvalue": _number_text(coordinate * coordinate_scale),
                "unit": coordinate_unit,
            },
        )


def _append_line(
    composite: ET.Element,
    line_id: int,
    start: Point3,
    end: Point3,
    coordinate_scale: float,
    coordinate_unit: str,
) -> None:
    line = ET.SubElement(
        composite,
        _ocx_tag("Line3D"),
        {
            "id": "nplcid{}".format(line_id),
            _ocx_tag("GUIDRef"): _guid(),
        },
    )
    _append_point(
        line, "StartPoint", start, coordinate_scale, coordinate_unit
    )
    _append_point(line, "EndPoint", end, coordinate_scale, coordinate_unit)


def _append_arc(
    composite: ET.Element,
    arc_id: int,
    start: Point3,
    intermediate: Point3,
    end: Point3,
    coordinate_scale: float,
    coordinate_unit: str,
) -> None:
    arc = ET.SubElement(
        composite,
        _ocx_tag("CircumArc3D"),
        {
            "id": "nplcid{}".format(arc_id),
            _ocx_tag("GUIDRef"): _guid(),
        },
    )
    _append_point(
        arc, "StartPoint", start, coordinate_scale, coordinate_unit
    )
    _append_point(
        arc,
        "IntermediatePoint",
        intermediate,
        coordinate_scale,
        coordinate_unit,
    )
    _append_point(arc, "EndPoint", end, coordinate_scale, coordinate_unit)


def _get_or_create_cutby(panel: ET.Element) -> ET.Element:
    existing_nodes = [
        child for child in list(panel) if _local_name(child.tag) == "CutBy"
    ]
    if len(existing_nodes) > 1:
        raise ValueError("A panel must not contain more than one ocx:CutBy.")
    if existing_nodes:
        cutby = existing_nodes[0]
        if any(_local_name(child.tag) == "Hole2DContour" for child in cutby):
            raise ValueError(
                "Cannot mix InnerContour with an existing Hole2DContour."
            )
        return cutby

    cutby = ET.Element(_ocx_tag("CutBy"))
    insert_at = len(panel)
    for index, child in enumerate(list(panel)):
        if _local_name(child.tag) == "watertight":
            insert_at = index
            break
    panel.insert(insert_at, cutby)
    return cutby


def _append_inner_contour(
    cutby: ET.Element,
    opening: GridOpening,
    x_ref_id: str,
    y_ref_id: str,
    inner_id: int,
    curve_ids: Sequence[int],
    composite_id: int,
    coordinate_scale: float,
    coordinate_unit: str,
) -> ET.Element:
    center = (
        0.5 * (opening.x_min + opening.x_max),
        0.5 * (opening.y_min + opening.y_max),
        opening.z,
    )
    center_text = " ".join(
        _number_text(value * coordinate_scale) for value in center
    )
    opening_name = "HO{}x{}".format(
        _number_text(OPENING_WIDTH_MM),
        _number_text(OPENING_HEIGHT_MM),
    )

    inner = ET.Element(
        _ocx_tag("InnerContour"),
        {
            "openingName": opening_name,
            "openingType": "NormalOpening",
            "URefId": x_ref_id,
            "UOffset": _number_text(center[0] - opening.x_min),
            "VRefId": y_ref_id,
            "VOffset": _number_text(center[1] - opening.y_min),
            "UDirection": "1 0 0",
            "VDirection": "0 1 0",
            "AxisAngle": "90",
            "CenterPoint": center_text,
            "id": str(inner_id),
            _ocx_tag("GUIDRef"): _guid(),
        },
    )
    composite = ET.SubElement(
        inner,
        _ocx_tag("CompositeCurve3D"),
        {
            "id": "nplcid{}".format(composite_id),
            _ocx_tag("GUIDRef"): _guid(),
        },
    )

    lower_right = (
        center[0] + OPENING_RADIUS_MM,
        center[1] - OPENING_HALF_STRAIGHT_MM,
        opening.z,
    )
    lower_tip = (
        center[0],
        center[1] - OPENING_WIDTH_MM / 2.0,
        opening.z,
    )
    lower_left = (
        center[0] - OPENING_RADIUS_MM,
        center[1] - OPENING_HALF_STRAIGHT_MM,
        opening.z,
    )
    upper_left = (
        center[0] - OPENING_RADIUS_MM,
        center[1] + OPENING_HALF_STRAIGHT_MM,
        opening.z,
    )
    upper_tip = (
        center[0],
        center[1] + OPENING_WIDTH_MM / 2.0,
        opening.z,
    )
    upper_right = (
        center[0] + OPENING_RADIUS_MM,
        center[1] + OPENING_HALF_STRAIGHT_MM,
        opening.z,
    )

    _append_arc(
        composite,
        curve_ids[0],
        lower_right,
        lower_tip,
        lower_left,
        coordinate_scale,
        coordinate_unit,
    )
    _append_line(
        composite,
        curve_ids[1],
        lower_left,
        upper_left,
        coordinate_scale,
        coordinate_unit,
    )
    _append_arc(
        composite,
        curve_ids[2],
        upper_left,
        upper_tip,
        upper_right,
        coordinate_scale,
        coordinate_unit,
    )
    _append_line(
        composite,
        curve_ids[3],
        upper_right,
        lower_right,
        coordinate_scale,
        coordinate_unit,
    )

    parameters = ET.SubElement(inner, _ocx_tag("OpeningParameters"))
    ET.SubElement(
        parameters,
        _ocx_tag("OpeningParameter"),
        {
            "name": "Pub_DS_W",
            "value": _number_text(OPENING_WIDTH_MM * coordinate_scale),
            "unit": coordinate_unit,
        },
    )
    ET.SubElement(
        parameters,
        _ocx_tag("OpeningParameter"),
        {
            "name": "Pub_DS_H",
            "value": _number_text(OPENING_HEIGHT_MM * coordinate_scale),
            "unit": coordinate_unit,
        },
    )
    slot_index = next(
        (
            index
            for index, child in enumerate(list(cutby))
            if _local_name(child.tag) == "SlotContour"
        ),
        len(cutby),
    )
    cutby.insert(slot_index, inner)
    return inner


def append_cutby_for_grid_regions(
    panel: ET.Element,
    extraction_result,
    x_list: Sequence[float],
    y_list: Sequence[float],
    ref_dict: MutableMapping[str, str],
    xrefplanes: ET.Element,
    yrefplanes: ET.Element,
    *,
    start_id: int,
    coordinate_scale: float = DEFAULT_COORDINATE_SCALE,
    coordinate_unit: str = DEFAULT_COORDINATE_UNIT,
    boolean_tolerance: float = 0.001,
    min_overlap_area: float = 0.0001,
) -> CutByWriteResult:
    """Append one fixed obround InnerContour for every occupied XY grid cell.

    Geometry and grid values are expected in millimetres. The original OCC
    faces are never modified: temporary rectangle faces are used only for a
    positive-area common test.
    OCX coordinates and opening sizes are written
    in metres using the project's existing ``unit=\"Um\"`` convention.
    """
    if not isinstance(panel, ET.Element):
        raise TypeError("panel must be an xml.etree.ElementTree.Element.")
    if not isinstance(xrefplanes, ET.Element) or not isinstance(
        yrefplanes, ET.Element
    ):
        raise TypeError("xrefplanes and yrefplanes must be XML elements.")
    if not isinstance(ref_dict, MutableMapping):
        raise TypeError("ref_dict must be a mutable mapping.")
    if not math.isfinite(coordinate_scale) or coordinate_scale <= 0.0:
        raise ValueError("coordinate_scale must be finite and positive.")
    if not isinstance(coordinate_unit, str) or not coordinate_unit.strip():
        raise ValueError("coordinate_unit must not be empty.")
    if not math.isfinite(boolean_tolerance) or boolean_tolerance <= 0.0:
        raise ValueError("boolean_tolerance must be finite and positive.")
    if not math.isfinite(min_overlap_area) or min_overlap_area <= 0.0:
        raise ValueError("min_overlap_area must be finite and positive.")

    x_values = _normalized_breakpoints(
        x_list, "x", boolean_tolerance
    )
    y_values = _normalized_breakpoints(
        y_list, "y", boolean_tolerance
    )
    openings = _occupied_cells(
        extraction_result,
        x_values,
        y_values,
        boolean_tolerance,
        min_overlap_area,
    )

    allocator = _IdAllocator(start_id)
    cutby = _get_or_create_cutby(panel) if openings else None
    cutby_nodes: List[ET.Element] = [] if cutby is None else [cutby]
    for opening in openings:
        # Reserve IDs in the same logical order as the ocx.docx example:
        # InnerContour, four curves, CompositeCurve3D, then new references.
        inner_id = allocator.take()
        curve_ids = [allocator.take() for _ in range(4)]
        composite_id = allocator.take()
        x_ref_id = _get_or_create_refplane(
            xrefplanes,
            "X",
            opening.x_min,
            coordinate_scale,
            boolean_tolerance,
            coordinate_unit,
            ref_dict,
            allocator,
        )
        y_ref_id = _get_or_create_refplane(
            yrefplanes,
            "Y",
            opening.y_min,
            coordinate_scale,
            boolean_tolerance,
            coordinate_unit,
            ref_dict,
            allocator,
        )
        _append_inner_contour(
            cutby,
            opening,
            x_ref_id,
            y_ref_id,
            inner_id,
            curve_ids,
            composite_id,
            coordinate_scale,
            coordinate_unit,
        )

    return CutByWriteResult(openings, cutby_nodes, allocator.next_id)


__all__ = [
    "CutByWriteResult",
    "GridOpening",
    "append_cutby_for_grid_regions",
    "next_available_ocx_id",
]
