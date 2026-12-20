# -*- coding: utf-8 -*-
"""
Helpers for exporting longitudinal placement rules from the Y-generation flow.

This module is intentionally side-effect free except for the explicit JSON
writers. The existing geometry generators can call these helpers with values
they already computed, so exporting rules does not change the generation logic.
"""

import json
import os
from datetime import datetime
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple


DEFAULT_INNERY_RULES_PATH = os.path.join("data", "innerY_longitudinal_z_rules.json")
DEFAULT_LONGITUDINAL_RULES_PATH = os.path.join("data", "longitudinal_rules.json")


def _as_float(value: Any) -> Optional[float]:
    if value is None:
        return None
    return float(value)


def _clean_number(value: Any) -> Optional[float]:
    value = _as_float(value)
    if value is None:
        return None
    return int(value) if value.is_integer() else value


def _write_json(path: str, data: Dict[str, Any]) -> None:
    output_dir = os.path.dirname(path)
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2)


def _read_json(path: str, default: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    if not os.path.isfile(path):
        return {} if default is None else default
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    return data if isinstance(data, dict) else ({} if default is None else default)


def now_iso() -> str:
    return datetime.now().isoformat(timespec="seconds")


def _coordinate_key(value: Any) -> Optional[float]:
    value = _as_float(value)
    return None if value is None else round(value, 6)


def _sort_rule_coordinate(rule: Dict[str, Any], axis: str) -> Tuple[bool, float]:
    value = _as_float(rule.get(axis))
    return value is None, 0.0 if value is None else value


def merge_y_rules(rules: Iterable[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Deduplicate Y rules, keeping grider over stiffener at the same Y."""

    merged: Dict[Optional[float], Dict[str, Any]] = {}
    for rule in rules:
        key = _coordinate_key(rule.get("y"))
        existing = merged.get(key)
        if existing is None or rule.get("type") == "grider":
            merged[key] = rule
    return sorted(merged.values(), key=lambda rule: _sort_rule_coordinate(rule, "y"))


def merge_z_rules(rules: Iterable[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Deduplicate Z rules using stiffener range but panel type on collisions."""

    merged: Dict[Optional[float], Dict[str, Any]] = {}
    for rule in rules:
        key = _coordinate_key(rule.get("z"))
        existing = merged.get(key)
        if existing is None:
            merged[key] = rule
            continue

        existing_type = existing.get("type")
        rule_type = rule.get("type")
        if existing_type == "panel" and rule_type == "stiffener":
            if existing.get("x_range") == [None, None]:
                continue
            merged[key] = {
                "z": rule.get("z"),
                "x_range": rule.get("x_range", [None, None]),
                "type": "panel",
            }
        elif existing_type == "stiffener" and rule_type == "panel":
            merged[key] = {
                "z": existing.get("z"),
                "x_range": existing.get("x_range", [None, None]),
                "type": "panel",
            }

    return sorted(merged.values(), key=lambda rule: _sort_rule_coordinate(rule, "z"))


def build_x_list(x_candidates: Iterable[Any]) -> List[float]:
    """Return the sorted, unique X candidates in the active input range."""

    values = [_clean_number(value) for value in x_candidates]
    return sorted({value for value in values if value is not None})


def make_panel_z_rule(
    curz: Any,
    nextz: Any,
    bounds: Sequence[Any],
    x_min: Any,
    x_max: Any,
    index: Optional[int] = None,
) -> Dict[str, Any]:
    """Build one z-panel rule from the live innerY loop state.

    Pass this helper the same values used by generate_innerY() immediately
    after get_bound(curz) and after the effective x_min/x_max are updated.
    """

    return {
        "z": _clean_number(curz),
        "x_range": [_clean_number(x_min), _clean_number(x_max)],
        "type": "panel",
    }


def build_innerY_z_rules(
    panel_rules: Iterable[Dict[str, Any]],
    all_stiffs: Iterable[Sequence[Any]],
    y_value: Any,
) -> List[Dict[str, Any]]:
    """Convert innerY panel loop data and all_stiffs into z_rules."""

    rules = list(panel_rules)
    for stiff in all_stiffs:
        start_p = stiff[0]
        end_p = stiff[1]
        z1 = _as_float(start_p[1])
        rules.append(
            {
                "z": _clean_number(z1),
                "x_range": [
                    _clean_number(min(float(start_p[0]), float(end_p[0]))),
                    _clean_number(max(float(start_p[0]), float(end_p[0]))),
                ],
                "type": "stiffener",
            }
        )

    return merge_z_rules(rules)


def export_innerY_longitudinal_z_rules(
    panel_rules: Iterable[Dict[str, Any]],
    all_stiffs: Iterable[Sequence[Any]],
    y_value: Any,
    output_path: str = DEFAULT_INNERY_RULES_PATH,
) -> Dict[str, Any]:
    """Write data/innerY_longitudinal_z_rules.json."""

    z_rules = build_innerY_z_rules(panel_rules, all_stiffs, y_value)
    data = {
        "source": "multiplan.cargo.y_planes.inner_bulkhead.generate_innerY",
        "unit": "mm",
        "generated_at": now_iso(),
        "z_rules": z_rules,
    }
    _write_json(output_path, data)
    return data


def build_girder_y_rules(lowestY_reslist: Iterable[Sequence[Any]]) -> List[Dict[str, Any]]:
    """Convert lowestY_reslist into flat y_rules entries."""

    rules = []
    for item in lowestY_reslist:
        y, xmin, xmax = item[:3]
        if xmin is None or xmax is None:
            continue
        rules.append(
            {
                "y": _clean_number(y),
                "x_range": [_clean_number(xmin), _clean_number(xmax)],
                "type": "grider",
            }
        )
    return rules


def build_stiffener_y_rules(
    y_stiff_list: Iterable[Any],
    shape_iges_path: str,
    x_candidates: Iterable[Any],
    find_edge_x_by_igs_func: Callable[..., List[Tuple[Any, Any, Any]]],
    z_limit: float = 900,
) -> List[Dict[str, Any]]:
    """Use find_edge_x_by_igs(...) to convert y_stiff_list into y rules."""

    edge_ranges = find_edge_x_by_igs_func(
        shape_iges_path,
        list(y_stiff_list),
        list(x_candidates),
        z_limit,
    )
    rules = []
    for item in edge_ranges:
        y, xmin, xmax = item[:3]
        if xmin is None or xmax is None:
            continue
        rules.append(
            {
                "y": _clean_number(y),
                "x_range": [_clean_number(xmin), _clean_number(xmax)],
                "type": "stiffener",
            }
        )
    return rules


def export_longitudinal_y_rules(
    lowestY_reslist: Iterable[Sequence[Any]],
    y_stiff_list: Iterable[Any],
    shape_iges_path: str,
    x_candidates: Iterable[Any],
    find_edge_x_by_igs_func: Callable[..., List[Tuple[Any, Any, Any]]],
    output_path: str = DEFAULT_LONGITUDINAL_RULES_PATH,
    innerY_rules_path: str = DEFAULT_INNERY_RULES_PATH,
    output_x_list:Optional[Iterable[Any]] = None,
    forbidden_x_boundaries_list:Optional[Dict[str, Any]] = None,
    fourth_deck_z_mm: Optional[float] = None,
) -> Dict[str, Any]:
    """Write the unified file with y_rules and any existing z_rules."""

    existing_inner = _read_json(innerY_rules_path)
    z_rules = existing_inner.get("z_rules", [])
    x_candidates = list(x_candidates)
    x_list = build_x_list(
        output_x_list if output_x_list is not None else x_candidates
    )
    y_rules = merge_y_rules(
        build_girder_y_rules(lowestY_reslist)
        + build_stiffener_y_rules(
            y_stiff_list=y_stiff_list,
            shape_iges_path=shape_iges_path,
            x_candidates=x_candidates,
            find_edge_x_by_igs_func=find_edge_x_by_igs_func,
        )
    )

    data: Dict[str, Any] = {
        "source": "multiplan.cargo.y_planes.y_planes.generate_y",
        "unit": "mm",
        "generated_at": now_iso(),
        "ship": {
            "length_mm": 366000
        },
        "boundary_rules": {
            "forbidden_x_boundaries": forbidden_x_boundaries_list,
        },
    }
    if fourth_deck_z_mm is not None:
        data["longitudinal_positioning"] = {
            "fourth_deck_z_mm": fourth_deck_z_mm
        }
    data["x_list"] = x_list
    data["z_rules"] = z_rules
    data["y_rules"] = y_rules
    _write_json(output_path, data)
    return data


def merge_innerY_z_rules_into_longitudinal(
    innerY_rules_path: str = DEFAULT_INNERY_RULES_PATH,
    longitudinal_rules_path: str = DEFAULT_LONGITUDINAL_RULES_PATH,
) -> Dict[str, Any]:
    """Refresh z_rules in data/longitudinal_rules.json after generate_innerY()."""

    inner_data = _read_json(innerY_rules_path)
    final_data = _read_json(
        longitudinal_rules_path,
        default={
            "source": "multiplan.cargo.y_planes.longitudinal_rules",
            "unit": "mm",
            "x_list": [],
            "z_rules": [],
            "y_rules": [],
        },
    )
    final_data["unit"] = final_data.get("unit", "mm")
    final_data["generated_at"] = now_iso()
    ordered_data = {
        key: value
        for key, value in final_data.items()
        if key not in {"x_list", "z_rules", "y_rules"}
    }
    ordered_data["x_list"] = final_data.get("x_list", [])
    ordered_data["z_rules"] = inner_data.get("z_rules", [])
    ordered_data["y_rules"] = final_data.get("y_rules", [])
    _write_json(longitudinal_rules_path, ordered_data)
    return ordered_data
