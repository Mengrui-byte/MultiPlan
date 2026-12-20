"""Multi-rule edge clipping variant for :mod:`fine_copy`.

The public ``generate_edges_from_igs`` signature intentionally matches
``fine_copy.generate_edges_from_igs``.  With ``enable_clip=True``, the three
clip arguments may be parallel sequences.  Rule ``i`` is formed from
``clip_axis[i]``, ``clip_value[i]``, and ``keep_side[i]``; all rules are
applied in order, so their result is the intersection of the half-spaces.

Scalar values are still accepted as one rule for compatibility with existing
callers.

Example::

    clip_value=[1000.0, -500.0]
    clip_axis=["z", "y"]
    keep_side=[">", "<"]
"""

from collections.abc import Mapping
import math

from fine_copycopy import (
    add_StiffenedBy,
    axis_index,
    clip_edge_by_axis,
    edge_points,
    export_shape_and_edges_to_igs,
    face_edges,
    filter_edge_by_axis,
    read_shape_and_faces_from_igs,
    section_face_by_axis_value,
)


def _as_rule_values(parameter_name, value):
    """Return a scalar as one value, or materialize an ordered rule sequence."""
    if isinstance(value, (str, bytes)):
        return [value]

    if isinstance(value, (Mapping, set, frozenset)):
        raise ValueError(
            f"{parameter_name} must be a scalar or an ordered sequence of rules"
        )

    try:
        return list(value)
    except TypeError:
        return [value]


def _normalize_clip_rules(clip_value, clip_axis, keep_side):
    """Validate clip inputs and return ``(axis, value, side)`` rule tuples."""
    if clip_axis is None:
        raise ValueError("enable_clip=True requires clip_axis")
    if clip_value is None:
        raise ValueError("enable_clip=True requires clip_value")
    if keep_side is None:
        raise ValueError("enable_clip=True requires keep_side")

    values = _as_rule_values("clip_value", clip_value)
    axes = _as_rule_values("clip_axis", clip_axis)
    sides = _as_rule_values("keep_side", keep_side)

    rule_count = len(values)
    if rule_count == 0:
        raise ValueError("clip_value, clip_axis, and keep_side must not be empty")
    if len(axes) != rule_count or len(sides) != rule_count:
        raise ValueError(
            "clip_value, clip_axis, and keep_side must have the same length"
        )

    rules = []
    for index, (value, axis, side) in enumerate(zip(values, axes, sides)):
        if not isinstance(axis, str):
            raise ValueError(f"clip_axis[{index}] must be 'x', 'y', or 'z'")

        normalized_axis = axis.lower()
        try:
            axis_index(normalized_axis)
        except ValueError as error:
            raise ValueError(
                f"clip_axis[{index}] must be 'x', 'y', or 'z'"
            ) from error

        if side not in (">", "<"):
            raise ValueError(f"keep_side[{index}] must be '>' or '<'")

        try:
            normalized_value = float(value)
        except (TypeError, ValueError) as error:
            raise ValueError(f"clip_value[{index}] must be a number") from error

        if not math.isfinite(normalized_value):
            raise ValueError(f"clip_value[{index}] must be finite")

        rules.append((normalized_axis, normalized_value, side))

    return rules


def _clip_edge_by_rules(edge, clip_rules):
    """Apply every validated half-space rule to an edge in declaration order."""
    clipped_edges = [edge]

    for clip_axis, clip_value, keep_side in clip_rules:
        next_edges = []
        for current_edge in clipped_edges:
            next_edges.extend(
                clip_edge_by_axis(
                    edge=current_edge,
                    clip_axis=clip_axis,
                    clip_value=clip_value,
                    keep_side=keep_side,
                )
            )

        if not next_edges:
            return []

        clipped_edges = next_edges

    return clipped_edges


def generate_edges_from_faces(
    ref_dict, panel_dict, refplanes,
    faces,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">",
    center_value=None,
    tag=None
):
    """Generate edges from faces, applying zero or more clipping rules."""
    value_axis = value_axis.lower()
    edge_axis = edge_axis.lower()

    axis_index(value_axis)
    axis_index(edge_axis)

    clip_rules = (
        _normalize_clip_rules(clip_value, clip_axis, keep_side)
        if enable_clip
        else ()
    )

    edge_items = []

    for face_index, face in enumerate(faces):
        edges, x_value = face_edges(face)
        flag = True
        if center_value is not None:
            flag = False
            for x in center_value:
                if abs(x - x_value) <= 1e-6:
                    flag = True
                    continue

        if flag is not True:
            continue

        ref_name = "X" + str(x_value)
        x_refid = ref_dict[ref_name]
        refid = (x_refid,)
        if refid in panel_dict.keys():
            panel = panel_dict[refid]
        else:
            panel = None

        for value in value_list:
            value = float(value)

            raw_edges = section_face_by_axis_value(
                face=face,
                value_axis=value_axis,
                value=value,
            )

            for raw_edge in raw_edges:
                if not filter_edge_by_axis(raw_edge, edge_axis):
                    continue

                if enable_clip:
                    clipped_edges = _clip_edge_by_rules(raw_edge, clip_rules)
                else:
                    clipped_edges = [raw_edge]

                for edge in clipped_edges:
                    edge_items.append({
                        "face_index": face_index,
                        "value_axis": value_axis,
                        "value": value,
                        "edge_axis": edge_axis,
                        "enable_clip": enable_clip,
                        "clip_axis": clip_axis,
                        "clip_value": clip_value,
                        "keep_side": keep_side,
                        "edge": edge,
                    })

                    p1, p2 = edge_points(edge)
                    if p1.Y() == p2.Y():
                        ref_info = [[ref_dict["Y0.0"], p1.Y()]]
                    if p1.Z() == p2.Z():
                        ref_info = [[ref_dict["Z0.0"], p1.Z()]]

                    if panel:
                        add_StiffenedBy(
                            panel,
                            [p1.X() / 1000.0, p1.Y() / 1000.0, p1.Z() / 1000.0],
                            [p2.X() / 1000.0, p2.Y() / 1000.0, p2.Z() / 1000.0],
                            ref_info,
                            tag
                        )

    return edge_items


def generate_edges_from_igs(
    ref_dict, panel_dict, refplanes,
    input_igs,
    output_igs,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">",
    center_value=None,
    tag=None,
):
    """Generate, multi-rule clip, export, and return edge items from an IGES file."""
    shape, faces = read_shape_and_faces_from_igs(input_igs)

    print(f"Read face count: {len(faces)}")

    edge_items = generate_edges_from_faces(
        ref_dict,
        panel_dict,
        refplanes,
        faces=faces,
        value_list=value_list,
        value_axis=value_axis,
        edge_axis=edge_axis,
        enable_clip=enable_clip,
        clip_value=clip_value,
        clip_axis=clip_axis,
        keep_side=keep_side,
        center_value=center_value,
        tag=tag
    )

    print(f"Generated edge count: {len(edge_items)}")

    export_shape_and_edges_to_igs(
        shape=shape,
        edge_items=edge_items,
        output_path=output_igs,
    )

    return edge_items
