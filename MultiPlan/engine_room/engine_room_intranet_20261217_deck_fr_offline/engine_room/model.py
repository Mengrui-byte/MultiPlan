"""Case inputs and the geometry shared by exporters."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from OCC.Core.TopoDS import TopoDS_Edge, TopoDS_Face, TopoDS_Shape, TopoDS_Wire

    from .compartment_faces import CompartmentFace


LAYOUT_STIFFENER_KINDS = frozenset((
    "deck_longitudinal", "longitudinal_beam", "debug_rib", "compartment_stiffener",
))


@dataclass(frozen=True)
class LineRequest:
    id: str
    kind: str
    axis: str
    position_mm: float


@dataclass(frozen=True)
class DeckCase:
    panel_id: str
    z_mm: float
    x_bounds_mm: tuple[float, float]
    y_bounds_mm: tuple[float, float]
    seed_xy_mm: tuple[float, float]
    lines: tuple[LineRequest, ...]
    expected_openings: int | None
    confirmed_longitudinal_extent_mm: float | None = None
    parent_panel_id: str | None = None
    z_end_mm: float | None = None
    camber_yz_mm: tuple[tuple[float, float], ...] = ()


@dataclass(frozen=True)
class FrameCase:
    id: str
    station_id: str
    x_mm: float
    depth_mm: float
    lower_panel_id: str
    upper_panel_id: str


@dataclass(frozen=True)
class BeamWebCase:
    id: str
    panel_id: str
    candidate_id: str
    y_mm: float
    height_mm: float
    placement: str
    start_station_id: str
    start_x_mm: float
    end_frame_id: str


@dataclass(frozen=True)
class CompartmentRule:
    id: str
    values_mm: tuple[float, ...]
    value_axis: str
    edge_axis: str


@dataclass(frozen=True)
class SkippedComponent:
    id: str
    kind: str
    unselected_deck_ids: tuple[str, ...]
    skipped_frame_id: str | None = None


@dataclass(frozen=True)
class HullInwardReferenceCase:
    offset_mm: float
    stations: tuple[tuple[str, float], ...]
    sample_face_station_id: str | None
    tolerances_mm: tuple[float, ...]
    show_full_bands: bool = False


@dataclass(frozen=True)
class HullEdgeTerminationCase:
    stations: tuple[tuple[str, float], ...]
    missing_frame: str


@dataclass(frozen=True)
class DeckBoundarySettings:
    z_values_mm: tuple[float, ...]
    y_stations_mm: tuple[float, ...]
    min_dist_required_mm: float
    template_radius_mm: float
    fr_ranges: dict[str, tuple[str, str]] = field(default_factory=dict)

    def applies_to(self, deck: DeckCase, tolerance: float) -> bool:
        return deck.z_mm in self.z_values_mm and (
            deck.z_end_mm is None or abs(deck.z_end_mm - deck.z_mm) <= tolerance
        )


@dataclass(frozen=True)
class BulkheadCase:
    station_id: str
    x_mm: float
    lower_panel_id: str | None
    upper_panel_id: str


@dataclass(frozen=True)
class LongitudinalBulkheadCase:
    id: str
    y_mm: float
    start_station_id: str
    end_station_id: str
    x_bounds_mm: tuple[float, float]
    upper_panel_id: str
    forward_seam_x_mm: tuple[float, float] | None = None


@dataclass(frozen=True)
class OverviewCase:
    hull_coverage_x_mm: tuple[float, float]
    bottom_panel_id: str
    bottom_profile_xz_mm: tuple[tuple[float, float], ...]
    watertight_bulkheads: tuple[BulkheadCase, ...]
    profile_rules_source: Path
    adaptive_deck_panel_ids: tuple[str, ...] = ()
    longitudinal_bulkheads: tuple[LongitudinalBulkheadCase, ...] = ()
    wall_bay_ids: tuple[str, ...] = ()
    upper_panel_id: str | None = None
    upper_profile_yz_mm: tuple[tuple[float, float], ...] = ()
    skip_opening_marker_ids: tuple[str, ...] = ()


@dataclass(frozen=True)
class PreviewCase:
    hull_igs: Path
    opening_igs: Path | None
    compartments: tuple[Path, ...]
    rule_source: Path | None
    tolerance_mm: float
    decks: tuple[DeckCase, ...]
    transverse_frames: tuple[FrameCase, ...] = ()
    longitudinal_beam_webs: tuple[BeamWebCase, ...] = ()
    deck_stiffeners: bool = True
    compartment_overlay: bool = True
    compartment_rules: tuple[CompartmentRule, ...] = ()
    compartment_rule_source: Path | None = None
    skipped_components: tuple[SkippedComponent, ...] = ()
    hull_inward_reference: HullInwardReferenceCase | None = None
    hull_edge_termination: HullEdgeTerminationCase | None = None
    overview: OverviewCase | None = None
    allow_partial_iges: bool = False
    profile_stations: tuple[tuple[str, float], ...] = ()
    strong_frame_station_ids: tuple[str, ...] = ()
    deck_boundary_trim: DeckBoundarySettings | None = None


def select_decks(case: PreviewCase, selection: object) -> PreviewCase:
    if selection is None:
        return case
    if not isinstance(selection, list) or not selection or any(
        not isinstance(panel_id, str) or not panel_id.strip() for panel_id in selection
    ):
        raise ValueError('selected_decks 必须为 null（全部）或非空甲板 ID 列表，例如 ["DECK_4TH"]。')
    selected = set(selection)
    if len(selected) != len(selection):
        raise ValueError("selected_decks 中有重复的甲板 ID。")
    available = {deck.panel_id for deck in case.decks}
    if unknown := selected - available:
        raise ValueError(
            f"selected_decks 找不到甲板 ID：{', '.join(sorted(unknown))}。"
            f"可选 ID：{', '.join(deck.panel_id for deck in case.decks)}。"
        )

    skipped_frames = {}
    for frame in case.transverse_frames:
        unselected = tuple(panel_id for panel_id in (frame.lower_panel_id, frame.upper_panel_id)
                           if panel_id not in selected)
        if unselected:
            skipped_frames[frame.id] = SkippedComponent(frame.id, "transverse_frame", unselected)

    # Each web's host deck is one of its end frame's two decks (validated by load_case).
    skipped_webs = tuple(
        SkippedComponent(web.id, "longitudinal_beam_web",
                         skipped_frames[web.end_frame_id].unselected_deck_ids, web.end_frame_id)
        for web in case.longitudinal_beam_webs if web.end_frame_id in skipped_frames
    )
    overview = case.overview
    skipped_bulkheads = []
    if overview:
        bulkheads = []
        for bulkhead in overview.watertight_bulkheads:
            unselected = tuple(panel for panel in (bulkhead.lower_panel_id, bulkhead.upper_panel_id)
                               if panel is not None and panel not in selected)
            if unselected:
                skipped_bulkheads.append(SkippedComponent(bulkhead.station_id, "watertight_bulkhead", unselected))
            else:
                bulkheads.append(bulkhead)
        longitudinal = tuple(wall for wall in overview.longitudinal_bulkheads if wall.upper_panel_id in selected)
        skipped_bulkheads.extend(
            SkippedComponent(wall.id, "longitudinal_bulkhead", (wall.upper_panel_id,))
            for wall in overview.longitudinal_bulkheads if wall.upper_panel_id not in selected
        )
        overview = replace(overview, watertight_bulkheads=tuple(bulkheads), longitudinal_bulkheads=longitudinal,
                           adaptive_deck_panel_ids=tuple(i for i in overview.adaptive_deck_panel_ids if i in selected))
    return replace(
        case,
        decks=tuple(deck for deck in case.decks if deck.panel_id in selected),
        transverse_frames=tuple(frame for frame in case.transverse_frames if frame.id not in skipped_frames),
        longitudinal_beam_webs=tuple(web for web in case.longitudinal_beam_webs
                                     if web.end_frame_id not in skipped_frames),
        skipped_components=(*skipped_frames.values(), *skipped_webs, *skipped_bulkheads),
        overview=overview,
    )


def load_overview(data, path, decks, stations, tolerance) -> OverviewCase | None:
    if data is None:
        return None
    coverage = tuple(map(float, data["hull_coverage_x_mm"]))
    if len(coverage) != 2 or not all(map(math.isfinite, coverage)) or coverage[1] - coverage[0] <= tolerance:
        raise ValueError("已验证船壳 X 范围需要递增的有限坐标。")
    bottom = data["bottom_panel_id"]
    points = tuple(tuple(map(float, point)) for point in data["bottom_profile_xz_mm"])
    if (bottom not in decks or len(points) < 2
            or any(len(point) != 2 or not all(map(math.isfinite, point)) for point in points)
            or any(right[0] - left[0] <= tolerance for left, right in zip(points, points[1:]))
            or (points[0][0], points[-1][0]) != decks[bottom].x_bounds_mm):
        raise ValueError("双层底需要覆盖目标 X 范围且按 X 递增的 (X, Z) 折线点。")
    source = (path.parent / data["profile_rules_source"]).resolve(strict=True)
    if not source.is_file():
        raise ValueError("型材调整规则必须是一个有效文件。")
    walls = []
    for item in data.get("watertight_bulkheads", ()):
        station_id, upper = item["station_id"], item["upper_panel_id"]
        # Without a lower panel, use the local hull contour down to the keel.
        lower = item.get("lower_panel_id")
        if station_id not in stations or any(wall.station_id == station_id for wall in walls):
            raise ValueError(f"水密舱壁肋位 {station_id} 未定义或重复。")
        x = float(stations[station_id])
        panel_ids = (upper,) if lower is None else (lower, upper)
        if lower == upper or any(panel not in decks
                                 or not decks[panel].x_bounds_mm[0] <= x <= decks[panel].x_bounds_mm[1]
                                 for panel in panel_ids):
            raise ValueError(f"水密舱壁 {station_id} 的关联板面需要覆盖本肋位。")
        walls.append(BulkheadCase(station_id, x, lower, upper))
    adaptive = tuple(data.get("adaptive_deck_panel_ids", ()))
    if len(adaptive) != len(set(adaptive)) or any(panel not in decks for panel in adaptive):
        raise ValueError("船壳自适应甲板须引用不重复的有效甲板 ID。")
    camber_id = data.get("upper_panel_id")
    profile = tuple(tuple(map(float, point)) for point in data.get("upper_profile_yz_mm", ()))
    if profile or camber_id:
        if (camber_id not in decks or camber_id == bottom or len(profile) != 4
                or any(len(point) != 2 or not all(map(math.isfinite, point)) for point in profile)
                or any(b[0]-a[0] <= tolerance for a,b in zip(profile,profile[1:]))
                or not profile[1][0] < 0 < profile[2][0]
                or any(abs(point[1]-decks[camber_id].z_mm)>tolerance for point in profile[1:3])
                or any(point[1]>decks[camber_id].z_mm+tolerance for point in profile)
                or profile[0][0]<decks[camber_id].y_bounds_mm[0]-tolerance
                or profile[-1][0]>decks[camber_id].y_bounds_mm[1]+tolerance):
            raise ValueError("梁拱需要顶甲板范围内按 Y 递增的四个 (Y, Z) 点，中段应与顶甲板标高一致。")
    longitudinal = []
    for item in data.get("longitudinal_bulkheads", ()):
        ident, upper = item["id"], item["upper_panel_id"]
        y = float(item["y_mm"])
        start, end = item["start_station_id"], item["end_station_id"]
        if (not isinstance(ident, str) or not ident.strip()
                or any(wall.id == ident for wall in longitudinal)
                or not math.isfinite(y) or upper not in decks or start not in stations or end not in stations):
            raise ValueError(f"纵舱壁 {ident} 的平面、肋位或上边界配置无效。")
        x_bounds = float(stations[start]), float(stations[end])
        if x_bounds[1] - x_bounds[0] <= tolerance:
            raise ValueError(f"纵舱壁 {ident} 需要递增的肋位范围。")
        seam = item.get("forward_seam_station_ids")
        seam_x = None
        if seam is not None:
            if (not isinstance(seam, list) or len(seam) != 2
                    or any(not isinstance(s, str) or s not in stations for s in seam)):
                raise ValueError(f"纵舱壁 {ident} 的 forward_seam_station_ids 须为两个已知肋位。")
            seam_x = float(stations[seam[0]]), float(stations[seam[1]])
            if seam_x[1] - seam_x[0] <= tolerance:
                raise ValueError(f"纵舱壁 {ident} 的 forward_seam_station_ids 须按 X 递增。")
        longitudinal.append(LongitudinalBulkheadCase(ident, y, start, end, x_bounds, upper, seam_x))
    bay_ids = tuple(data.get("wall_bay_ids", ()))
    if set(bay_ids) - {wall.id for wall in longitudinal}:
        raise ValueError("板格检查仅可指定已配置的纵舱壁。")
    skip_markers = data.get("skip_opening_marker_ids", [])
    if not isinstance(skip_markers, list) or any(not isinstance(i, str) or not i.strip() for i in skip_markers):
        raise ValueError("skip_opening_marker_ids 须为非空字符串列表。")
    return OverviewCase(coverage, bottom, points, tuple(walls), source, adaptive, tuple(longitudinal), bay_ids,
                        camber_id, profile, tuple(skip_markers))


def load_deck_boundary_settings(data, stations) -> DeckBoundarySettings | None:
    if data is None:
        return None
    if not isinstance(data, dict):
        raise ValueError("deck_boundary_trim 必须是对象或 null（关闭）。")
    zs = data.get("z_values_mm")
    if not isinstance(zs, list) or any(type(z) not in (int, float) or not math.isfinite(z) for z in zs):
        raise ValueError("deck_boundary_trim.z_values_mm 必须是有限数值列表，空列表表示不裁剪。")
    ys = tuple(sorted(map(float, data["y_stations_mm"])))
    clearance = float(data["min_dist_required_mm"])
    radius = float(data["template_radius_mm"])
    if (not stations or len(ys) < 3 or len(ys) != len(set(ys))
            or not all(map(math.isfinite, (*ys, clearance, radius)))
            or not ys[0] < 0 < ys[-1] or 0 not in ys or min(clearance, radius) <= 0):
        raise ValueError("甲板边界裁剪需要肋位表、跨中线且包含 Y=0 的测点、正净距和正圆角半径。")
    ranges = data.get("fr_ranges", {})
    if not isinstance(ranges, dict):
        raise ValueError("deck_boundary_trim.fr_ranges 须按甲板 ID 设置起止肋位。")
    for panel_id, pair in ranges.items():
        if (not isinstance(pair, list) or len(pair) != 2
                or any(not isinstance(fr, str) or fr not in stations for fr in pair)):
            raise ValueError(f"{panel_id} 的 fr_ranges 需要肋位表中已有的两个肋位。")
        low, high = (float(stations[fr]) for fr in pair)
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            raise ValueError(f"{panel_id} 的起止肋位须按 X 坐标递增。")
    return DeckBoundarySettings(tuple(map(float, zs)), ys, clearance, radius,
                                {key: tuple(pair) for key, pair in ranges.items()})


def load_hull_inward_reference(data, stations, default_tolerance, *, default_station_ids=None) -> HullInwardReferenceCase | None:
    if data is None:
        return None
    if not isinstance(data, dict):
        raise ValueError("hull_inward_reference 必须为对象或 null（关闭）。")
    automatic = "station_ids" not in data and default_station_ids is not None
    station_ids = default_station_ids if automatic else data.get("station_ids", list(stations))
    if (not isinstance(station_ids, list) or (not station_ids and not automatic)
            or any(not isinstance(station, str) or station not in stations for station in station_ids)
            or len(set(station_ids)) != len(station_ids)):
        raise ValueError("内缩肋位须引用横向肋位表，且至少有一个、不重复。")
    start_after = data.get("start_after_station_id")
    if start_after is not None:
        if not isinstance(start_after, str) or start_after not in stations:
            raise ValueError("内缩起点限位须引用横向肋位表。")
        start_x = float(stations[start_after])
        station_ids = [station for station in station_ids if float(stations[station]) > start_x]
    sample = data.get("sample_face_station_id")
    if sample is not None and sample not in station_ids:
        raise ValueError("内缩带面样例必须位于本次内缩肋位内。")
    show_full_bands = data.get("show_full_bands", False)
    if type(show_full_bands) is not bool or show_full_bands and sample is not None:
        raise ValueError("show_full_bands 需要布尔值，开启时应省略单档带面样例。")

    values = data.get("tolerances_mm", [default_tolerance])
    if (not isinstance(values, list) or not values
            or any(type(value) not in (int, float) or not math.isfinite(value) or value <= 0
                   for value in values)
            or any(first >= second for first, second in zip(values, values[1:]))):
        raise ValueError("内缩容差 tolerances_mm 须是从小到大排列的有效正数列表。")
    offset = data.get("offset_mm")
    if type(offset) not in (int, float) or not math.isfinite(offset) or offset <= 2 * values[-1]:
        raise ValueError("内缩量 offset_mm 须为有限数值，且大于两倍最大容差。")
    positions = sorted(((station, float(stations[station])) for station in station_ids),
                       key=lambda pair: pair[1])
    if len({x for _, x in positions}) != len(positions):
        raise ValueError("内缩肋位的 X 坐标重复。")
    return HullInwardReferenceCase(float(offset), tuple(positions), sample, tuple(map(float, values)),
                                   show_full_bands=show_full_bands)


def load_hull_edge_termination(data, stations, *, default_station_ids=None) -> HullEdgeTerminationCase | None:
    if data is None:
        return None
    if not isinstance(data, dict):
        raise ValueError("hull_edge_termination 必须是对象或 null（关闭）。")
    station_ids = data.get("station_ids", default_station_ids if default_station_ids is not None else list(stations))
    if (not isinstance(station_ids, list) or not station_ids
            or any(not isinstance(station, str) or station not in stations for station in station_ids)
            or len(set(station_ids)) != len(station_ids)):
        raise ValueError("收边强框须为横向肋位表中已知且不重复的肋位。")
    positions = sorted(((station, float(stations[station])) for station in station_ids),
                       key=lambda pair: pair[1])
    if len({x for _, x in positions}) != len(positions):
        raise ValueError("收边强框的 X 坐标重复。")
    missing_frame = data.get("missing_frame", "keep")
    if missing_frame not in ("keep", "skip", "error"):
        raise ValueError("missing_frame 须为 keep（预览保留）、skip（跳过）或 error（停止）。")
    return HullEdgeTerminationCase(tuple(positions), missing_frame)


def configured_lines(rules: dict, x_bounds, y_bounds, tolerance) -> tuple[LineRequest, ...]:
    offsets = sorted(map(float, rules["longitudinal_beam_offsets_mm"]))
    pitches = rules["deck_longitudinals"]
    if not offsets or any(not math.isfinite(value) or (value != 0 and value <= tolerance)
                          for value in offsets):
        raise ValueError("纵向强梁偏距须为 0（中心线）或大于容差的有限正数。")
    if any(right - left <= tolerance for left, right in zip(offsets, offsets[1:])):
        raise ValueError("纵向强梁偏距重复。")
    has_centerline = offsets[0] == 0
    side_offsets = offsets[1:] if has_centerline else offsets

    if "positions_mm" in pitches:
        longitudinal_offsets = sorted(map(float, pitches["positions_mm"]))
    else:
        # Older cases specify the two pitches for three-bay girder spans.
        # Select the pitch from each complete span, including the final 2730 mm span.
        inner_limit = float(pitches["inner_limit_mm"])
        allowed_pitches = (float(pitches["inner_pitch_mm"]), float(pitches["outer_pitch_mm"]))
        if (not side_offsets or not math.isfinite(inner_limit) or abs(inner_limit - side_offsets[0]) > tolerance
                or any(not math.isfinite(pitch) or pitch <= tolerance for pitch in allowed_pitches)):
            raise ValueError("旧间距配置需要有效间距，且内侧分界应与首根强梁对齐。")
        longitudinal_offsets = []
        left = 0.0
        for right in side_offsets:
            matches = [pitch for pitch in allowed_pitches if abs(3 * pitch - (right - left)) <= tolerance]
            if not matches:
                raise ValueError("三档强梁跨度与纵骨间距不一致，请提供明确的 positions_mm 坐标。")
            pitch = matches[0]
            longitudinal_offsets.extend((left + pitch, left + 2 * pitch))
            left = right
    extent = float(pitches.get("confirmed_max_abs_y_mm", offsets[-1]))
    if not math.isfinite(extent) or extent <= tolerance:
        raise ValueError("纵骨已确认范围必须为有效正数。")
    if any(not math.isfinite(value) or value <= tolerance or value > extent + tolerance
           for value in longitudinal_offsets):
        raise ValueError("纵骨坐标必须为已确认范围内的有限正数。")
    if any(right - left <= tolerance for left, right in zip(longitudinal_offsets, longitudinal_offsets[1:])):
        raise ValueError("普通纵骨坐标重复。")
    if any(abs(value - beam) <= tolerance for value in longitudinal_offsets for beam in offsets):
        raise ValueError("普通纵骨坐标与强梁位置重合，请核对明确的布置坐标。")

    lines = []
    if has_centerline and y_bounds[0] <= 0 <= y_bounds[1]:
        lines.append(LineRequest("LB-Y+0", "longitudinal_beam", "y", 0.0))
    for sign in (-1, 1):
        for offset in side_offsets:
            y = sign * offset
            if y_bounds[0] <= y <= y_bounds[1]:
                lines.append(LineRequest(f"LB-Y{y:+g}", "longitudinal_beam", "y", y))
    for offset in longitudinal_offsets:
        for sign in (-1, 1):
            y = sign * offset
            if y_bounds[0] <= y <= y_bounds[1]:
                lines.append(LineRequest(f"DL-Y{y:+g}", "deck_longitudinal", "y", y))
    for station, value in rules["transverse_stations_mm"].items():
        x = float(value)
        if not station or not math.isfinite(x):
            raise ValueError("横向肋位需要编号和有限 X 坐标。")
        if x_bounds[0] <= x <= x_bounds[1]:
            lines.append(LineRequest(station, "transverse_station", "x", x))
    return tuple(lines)


def load_case(path: Path) -> PreviewCase:
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    tolerance = float(data["tolerance_mm"])
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("容差必须为有限正数。")
    hull = (path.parent / data["hull_igs"]).resolve()
    openings = (path.parent / data["opening_igs"]).resolve() if data.get("opening_igs") else None
    rules = data.get("layout_rules")
    source = (path.parent / rules["source"]).resolve() if rules and rules.get("source") else None
    compartments = ()
    if data.get("compartment_dir"):
        directory = (path.parent / data["compartment_dir"]).resolve()
        compartments = tuple(sorted(p for p in directory.iterdir()
                                    if p.is_file() and p.suffix.lower() in (".igs", ".iges")))
        if not compartments:
            raise ValueError(f"舱室目录没有 IGS 输入：{directory}")

    legacy = "decks" not in data
    decks = []
    for item in ([data] if legacy else data["decks"]):
        z = float(item["z_mm"])
        x_min, x_max = map(float, item["x_bounds_mm"])
        y_min, y_max = map(float, item["y_bounds_mm"])
        seed_x, seed_y = map(float, item["seed_xy_mm"])
        if (not all(map(math.isfinite, (z, x_min, x_max, y_min, y_max, seed_x, seed_y)))
                or not (x_min < seed_x < x_max and y_min < seed_y < y_max)):
            raise ValueError(f"{item['panel_id']} 的坐标或区域种子无效。")
        x_bounds, y_bounds = (x_min, x_max), (y_min, y_max)
        lines = tuple(LineRequest(rib["id"], "debug_rib", "y", float(rib["y_mm"]))
                      for rib in item.get("ribs", ()))
        if legacy and not lines:
            raise ValueError("单甲板调试样例需要至少一条调试筋。")
        if rules:
            lines += configured_lines(rules, x_bounds, y_bounds, tolerance)
        ids = [line.id for line in lines]
        if len(set(ids)) != len(ids) or any(not line.id or not math.isfinite(line.position_mm) for line in lines):
            raise ValueError(f"{item['panel_id']} 的布线 ID 或坐标无效。")
        expected = 1 if legacy else item.get("expected_openings")
        if expected is not None and (type(expected) is not int or expected < 0):
            raise ValueError("预期开孔数必须为非负整数。")
        confirmed_extent = (
            float(rules["deck_longitudinals"].get("confirmed_max_abs_y_mm",
                                                max(rules["longitudinal_beam_offsets_mm"])))
            if rules else None
        )
        decks.append(DeckCase(item["panel_id"], z, x_bounds, y_bounds,
                              (seed_x, seed_y), lines, expected, confirmed_extent))

    deck_ids = [deck.panel_id for deck in decks]
    if not deck_ids or not all(deck_ids) or len(set(deck_ids)) != len(deck_ids):
        raise ValueError("需要至少一个板区，板区 ID 必须非空且唯一。")
    decks_by_id = {deck.panel_id: deck for deck in decks}
    stations = rules["transverse_stations_mm"] if rules else {}
    boundary = load_deck_boundary_settings(data.get("deck_boundary_trim"), stations)
    if boundary and (unknown := boundary.fr_ranges.keys() - decks_by_id.keys()):
        raise ValueError(f"deck_boundary_trim.fr_ranges 找不到甲板 ID：{', '.join(sorted(unknown))}。")
    strong_frame_ids = rules.get("strong_frame_station_ids") if rules else None
    if strong_frame_ids is not None and (
        not isinstance(strong_frame_ids, list) or not strong_frame_ids
        or any(not isinstance(station, str) or station not in stations for station in strong_frame_ids)
        or len(set(strong_frame_ids)) != len(strong_frame_ids)
    ):
        raise ValueError("强框清单 strong_frame_station_ids 须为横向肋位表中已知且不重复的肋位。")
    frames = []
    for item in data.get("transverse_frames", ()):
        frame_id, station_id = item["id"], item["station_id"]
        if not frame_id or any(frame.id == frame_id for frame in frames):
            raise ValueError("强框 ID 必须非空且唯一。")
        if station_id not in stations:
            raise ValueError(f"{frame_id} 的肋位 {station_id} 未在横向肋位表定义。")
        lower = decks_by_id.get(item["lower_panel_id"])
        upper = decks_by_id.get(item["upper_panel_id"])
        if lower is None or upper is None or upper.z_mm - lower.z_mm <= tolerance:
            raise ValueError(f"{frame_id} 需要两个标高递增的有效甲板。")
        x, depth = float(stations[station_id]), float(item["depth_mm"])
        if not math.isfinite(depth) or depth <= tolerance:
            raise ValueError(f"{frame_id} 的框深必须大于容差。")
        if not all(deck.x_bounds_mm[0] < x < deck.x_bounds_mm[1] for deck in (lower, upper)):
            raise ValueError(f"{frame_id} 的肋位不在上下甲板的建面范围内。")
        frames.append(FrameCase(frame_id, station_id, x, depth, lower.panel_id, upper.panel_id))

    frames_by_id = {frame.id: frame for frame in frames}
    beam_webs = []
    for item in data.get("longitudinal_beam_webs", ()):
        beam_id = item["id"]
        if not beam_id or any(beam.id == beam_id for beam in beam_webs):
            raise ValueError("纵向强梁腹板 ID 必须非空且唯一。")
        deck = decks_by_id.get(item["panel_id"])
        frame = frames_by_id.get(item["end_frame_id"])
        if deck is None or frame is None or deck.panel_id not in (frame.lower_panel_id, frame.upper_panel_id):
            raise ValueError(f"{beam_id} 需要一个与端部强框相接的甲板。")
        candidate_id = item["candidate_id"]
        candidate = next((line for line in deck.lines
                          if line.id == candidate_id and line.kind == "longitudinal_beam"), None)
        if candidate is None:
            raise ValueError(f"{beam_id} 找不到对应的甲板纵向强梁定位线 {candidate_id}。")
        start_station = item["start_station_id"]
        if start_station not in stations:
            raise ValueError(f"{beam_id} 的起始肋位 {start_station} 未在横向肋位表定义。")
        start_x = float(stations[start_station])
        if not deck.x_bounds_mm[0] <= start_x <= deck.x_bounds_mm[1] or abs(start_x - frame.x_mm) <= tolerance:
            raise ValueError(f"{beam_id} 的起点超出甲板范围或与终点重合。")
        height, placement = float(item["height_mm"]), item["placement"]
        if not math.isfinite(height) or height <= tolerance or placement not in ("above", "below"):
            raise ValueError(f"{beam_id} 需要有效梁高和板上或板下布置。")
        beam_webs.append(BeamWebCase(beam_id, deck.panel_id, candidate_id, candidate.position_mm,
                                    height, placement, start_station, start_x, frame.id))

    features = data.get("features", {})
    deck_stiffeners = features.get("deck_stiffeners", True)
    overlay = features.get("compartment_overlay", True)
    allow_partial_iges = features.get("allow_partial_iges", False)
    if type(allow_partial_iges) is not bool:
        raise ValueError("allow_partial_iges 必须为布尔值。")
    if type(deck_stiffeners) is not bool or type(overlay) is not bool:
        raise ValueError("布筋与舱室交线开关必须为布尔值。")
    compartment_data = data.get("compartment_stiffening", {})
    compartment_enabled = compartment_data.get("enabled", True)
    if type(compartment_enabled) is not bool:
        raise ValueError("舱室布筋开关必须为布尔值。")
    compartment_rules = []
    for item in (compartment_data.get("rules", ()) if compartment_enabled else ()):
        rule_id = item["id"]
        values = tuple(map(float, item["values_mm"]))
        value_axis, edge_axis = item["value_axis"], item["edge_axis"]
        if (not rule_id or any(rule.id == rule_id for rule in compartment_rules)
                or not values or not all(map(math.isfinite, values))
                or len(set(values)) != len(values)
                or value_axis not in ("x", "y", "z") or edge_axis not in ("x", "y", "z")
                or value_axis == edge_axis):
            raise ValueError("舱室布筋需要唯一规则 ID、有限坐标及不同的切面轴和筋线方向。")
        compartment_rules.append(CompartmentRule(rule_id, values, value_axis, edge_axis))
    if compartment_rules and not compartments:
        raise ValueError("舱室布筋需要提供 compartment_dir。")
    compartment_source = (
        (path.parent / compartment_data["source"]).resolve() if compartment_data.get("source") else None
    )
    for input_path in (hull, openings, source, compartment_source):
        if input_path is None:
            continue
        if not input_path.is_file():
            raise FileNotFoundError(f"找不到输入文件 {input_path}")
    overview = load_overview(data.get("overview"), path, decks_by_id, stations, tolerance)
    reference_station_ids = None
    if strong_frame_ids is not None:
        structural = set(strong_frame_ids)
        if overview:
            structural.update(wall.station_id for wall in overview.watertight_bulkheads)
        coverage = overview.hull_coverage_x_mm if overview else (-math.inf, math.inf)
        reference_station_ids = [station for station, x in stations.items()
                                 if station in structural and coverage[0] <= float(x) <= coverage[1]]
    case = PreviewCase(hull, openings, compartments, source, tolerance,
                       tuple(decks), tuple(frames), tuple(beam_webs),
                       deck_stiffeners, overlay, tuple(compartment_rules), compartment_source,
                       hull_inward_reference=load_hull_inward_reference(
                           data.get("hull_inward_reference"), stations, tolerance,
                           default_station_ids=reference_station_ids,
                       ),
                       hull_edge_termination=load_hull_edge_termination(
                           data.get("hull_edge_termination"), stations, default_station_ids=strong_frame_ids,
                        ), overview=overview, allow_partial_iges=allow_partial_iges,
                       profile_stations=tuple((ident, float(x)) for ident, x in stations.items()),
                       strong_frame_station_ids=tuple(strong_frame_ids or ()),
                       deck_boundary_trim=boundary)
    # Validate the complete case first, then skip dependents of unselected decks.
    return select_decks(case, data.get("selected_decks"))


@dataclass(frozen=True)
class DeckOpening:
    id: str
    source_wire_index: int
    boundary: TopoDS_Wire
    removed_area_mm2: float


@dataclass(frozen=True)
class LineSegment:
    id: str
    kind: str
    edge: TopoDS_Edge
    candidate: LineRequest | None = None
    host_face_id: str | None = None


@dataclass(frozen=True)
class DeckBuild:
    case: DeckCase
    face: TopoDS_Face
    openings: tuple[DeckOpening, ...]
    lines: tuple[LineSegment, ...]


@dataclass(frozen=True)
class FrameSide:
    case: FrameCase
    side: str
    face: TopoDS_Face
    lower_contact_mm: float
    upper_contact_mm: float

    @property
    def id(self) -> str:
        return f"{self.case.id}-{self.side}"


@dataclass(frozen=True)
class BeamWeb:
    case: BeamWebCase
    face: TopoDS_Face
    frame_side: FrameSide
    deck_contact_mm: float
    frame_contact_mm: float


@dataclass(frozen=True)
class CompartmentBuild:
    id: str
    source: Path
    faces: tuple[CompartmentFace, ...]
    lines: tuple[LineSegment, ...]
    rule_statistics: tuple[dict, ...]


@dataclass(frozen=True)
class Component:
    id: str
    kind: str
    shape: TopoDS_Shape
    attributes: dict
