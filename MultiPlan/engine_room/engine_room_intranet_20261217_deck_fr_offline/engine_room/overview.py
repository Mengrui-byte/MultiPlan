"""Build the extra structure and record the limits of the seven-level preview."""

from dataclasses import asdict, replace

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_VERTEX
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import topods
from OCC.Core.gp import gp_Pnt

from jicang.hull_plane_facesV2 import HullPlaneError, face_area
from jicang.platform_compartment_linesV2 import bounding_box, unique_subshapes

from .geometry import build_base_deck, edge_contact_length, measure_edge_contact
from .model import Component
from .structures import build_bottom_segment, build_hull_closed_bulkhead, build_watertight_bulkhead


def _bounds(shape):
    box = Bnd_Box()
    brepbndlib.AddOptimal(shape, box, False, False)
    return box.Get()


def with_deck_span(deck, low, high):
    seed_x, seed_y = deck.seed_xy_mm
    if not low < seed_x < high:
        seed_x = (low + high) / 2
    return replace(deck, x_bounds_mm=(low, high), seed_xy_mm=(seed_x, seed_y))


def _has_deck_section(hull, deck, x, tolerance):
    low_y, high_y = deck.y_bounds_mm
    ray = BRepBuilderAPI_MakeEdge(gp_Pnt(x, low_y, deck.z_mm), gp_Pnt(x, high_y, deck.z_mm)).Edge()
    section = BRepAlgoAPI_Section(ray, hull, False)
    section.SetNonDestructive(True)
    section.SetFuzzyValue(tolerance)
    section.Build()
    if not section.IsDone() or section.HasErrors() or section.Shape().IsNull():
        return False
    vertices = TopExp_Explorer(section.Shape(), TopAbs_VERTEX)
    ordinates = []
    while vertices.More():
        ordinates.append(BRep_Tool.Pnt(topods.Vertex(vertices.Current())).Y())
        vertices.Next()
    seed_y = deck.seed_xy_mm[1]
    return bool(ordinates) and min(ordinates) < seed_y - tolerance < seed_y + tolerance < max(ordinates)


def _bottom_ranges(profile, start, stop, tolerance):
    for i,((x0,z0),(x1,z1)) in enumerate(zip(profile,profile[1:]),1):
        a,b = max(start,x0),min(stop,x1)
        if b-a > 10*tolerance:
            slope = (z1-z0)/(x1-x0)
            yield i,a,b,z0+slope*(a-x0),z0+slope*(b-x0)


def _adaptive_deck_start(deck, hull, hull_x_min, verified_start, high, stations, tolerance, *, profile=()):
    target_start = deck.x_bounds_mm[0]
    if target_start >= verified_start - tolerance:
        return verified_start
    starts = sorted({x for x in (target_start, *(x for _, x in stations), *(x for x,_ in profile))
                     if x >= max(target_start, hull_x_min - tolerance) and x < verified_start - tolerance})
    def has_section(x):
        probe = deck
        if profile:
            a,b = next((a,b) for a,b in zip(profile,profile[1:]) if a[0]<=x<=b[0])
            z = a[1]+(b[1]-a[1])*(x-a[0])/(b[0]-a[0])
            probe = replace(deck,z_mm=z)
        return _has_deck_section(hull,probe,x,tolerance)
    spans = zip(starts, (*starts[1:], verified_start))
    usable = []
    for low, upper in reversed(tuple(spans)):
        # Probe just inside the station faces so an exposed hull cap does not
        # masquerade as side coverage at the station itself.
        inset = min(10 * tolerance, (upper - low) / 4)
        if not all(has_section(x) for x in (low + inset, (low + upper) / 2, upper - inset)):
            break
        usable.append(low)

    for low in reversed(usable):
        try:
            if profile:
                # Confirm each affected bottom segment at its own height. The
                # flat deck builder cannot certify an inclined interval.
                for _,a,b,z0,z1 in _bottom_ranges(profile,low,high,tolerance):
                    if a >= verified_start-tolerance:
                        break
                    part = build_bottom_segment(hull,(a,b),deck.y_bounds_mm,z0,z1,tolerance)
                    bounds = _bounds(part.face)
                    if abs(bounds[0]-a)>tolerance or abs(bounds[3]-b)>tolerance:
                        raise HullPlaneError("内底板探测段未覆盖候选肋位。")
                return low
            result = build_base_deck(hull, with_deck_span(deck, low, high), tolerance)
        except HullPlaneError:
            continue
        bounds = _bounds(result.face)
        if abs(bounds[0] - low) <= tolerance and abs(bounds[3] - high) <= tolerance:
            return low
    return verified_start


def deck_pieces(decks, hull, overview, tolerance, *, stations=()):
    hull_bounds = _bounds(hull)
    coverage = overview.hull_coverage_x_mm
    if coverage[0] < hull_bounds[0] - tolerance or coverage[1] > hull_bounds[3] + tolerance:
        raise ValueError("已验证 X 范围超出本次船壳输入，请核对范围与文件。")
    pieces, ranges = [], []
    for deck in decks:
        target_lo, target_hi = deck.x_bounds_mm
        low, high = max(target_lo, coverage[0]), min(target_hi, coverage[1])
        if high - low <= 10 * tolerance:
            raise ValueError(f"{deck.panel_id} 的目标范围与本次船壳覆盖范围没有有效交集。")
        if deck.panel_id in overview.adaptive_deck_panel_ids:
            profile = overview.bottom_profile_xz_mm if deck.panel_id == overview.bottom_panel_id else ()
            low = _adaptive_deck_start(deck, hull, hull_bounds[0], low, high, stations, tolerance,profile=profile)
        omitted = [[start, end] for start, end in ((target_lo, low), (high, target_hi))
                   if end - start > tolerance]
        ranges.append({
            "panel_id": deck.panel_id, "target_x_mm": [target_lo, target_hi],
            "coverage_x_mm": [low, high], "not_generated_x_mm": omitted,
        })
        if deck.panel_id != overview.bottom_panel_id:
            pieces.append(with_deck_span(deck, low, high))
            continue
        for index,start,stop,z0,z1 in _bottom_ranges(overview.bottom_profile_xz_mm,low,high,tolerance):
            pieces.append(replace(
                deck, panel_id=f"{deck.panel_id}-P{index:02d}", parent_panel_id=deck.panel_id,
                x_bounds_mm=(start, stop), z_mm=z0,
                z_end_mm=z1, seed_xy_mm=((start + stop) / 2, deck.seed_xy_mm[1]),
                lines=tuple(line for line in deck.lines
                            if line.axis != "x" or start <= line.position_mm <= stop),
            ))
    return tuple(pieces), ranges


def build_piece(hull, deck, tolerance):
    if deck.z_end_mm is None:
        return build_base_deck(hull, deck, tolerance)
    return build_bottom_segment(hull, deck.x_bounds_mm, deck.y_bounds_mm,
                                deck.z_mm, deck.z_end_mm, tolerance)


def panel_id(deck):
    return deck.parent_panel_id or deck.panel_id


def check_panel_ranges(deck_faces, ranges, tolerance, *, boundary_reports=None, upper_seams=None):
    seams = []
    for record in ranges:
        pieces = [(deck, face) for deck, face in deck_faces if panel_id(deck) == record["panel_id"]]
        bounds = [_bounds(face) for _, face in pieces]
        actual = [min(bound[0] for bound in bounds), max(bound[3] for bound in bounds)]
        expected_x = record["coverage_x_mm"]
        if boundary_reports and (report := boundary_reports.get(record["panel_id"])):
            if any(abs(value - expected) > tolerance for value, expected in zip(report["original_x_mm"], expected_x)):
                raise ValueError(f"{record['panel_id']} 裁剪前 X 端点与船壳覆盖范围不一致。")
            expected_x = report["trimmed_x_mm"]
            record["boundary_trim_x_mm"] = expected_x
        if any(abs(value - expected) > tolerance for value, expected in zip(actual, expected_x)):
            raise ValueError(f"{record['panel_id']} 板面实测 X 端点与声明覆盖不一致：{actual}。")
        record["actual_x_mm"] = actual
        for (first, first_face), (second, second_face) in zip(pieces, pieces[1:]):
            if first.camber_yz_mm:
                y,z = first.camber_yz_mm[-1]
                if (y,z) != second.camber_yz_mm[0]:
                    raise ValueError("顶甲板相邻折点坐标不同。")
                lengths = [edge_contact_length(f,g,"y",y,tolerance) for f,g in
                           ((first_face,second_face),(second_face,first_face))]
                if upper_seams is not None:
                    upper_seams.append({"first":first.panel_id,"second":second.panel_id,
                                        "y_mm":y,"z_mm":z,"contact_mm":min(lengths)})
                continue
            x = first.x_bounds_mm[1]
            if abs(x - second.x_bounds_mm[0]) > tolerance:
                raise ValueError(f"{first.panel_id} 和 {second.panel_id} 的分段范围存在间隙。")
            first_length = edge_contact_length(first_face, second_face, "x", x, tolerance)
            second_length = edge_contact_length(second_face, first_face, "x", x, tolerance)
            seams.append({"first": first.panel_id, "second": second.panel_id, "x_mm": x,
                          "z_mm": first.z_end_mm, "contact_mm": min(first_length, second_length)})
    return seams


def _panel_z_at(deck, x):
    low, high = deck.x_bounds_mm
    if deck.z_end_mm is None:
        return deck.z_mm
    return deck.z_mm + (x - low) / (high - low) * (deck.z_end_mm - deck.z_mm)


def _bulkhead_panel_contact(wall_face, deck_face, deck, z, tolerance):
    boundary, contact = measure_edge_contact(wall_face, deck_face, "z", z, tolerance)
    complete = boundary > tolerance and abs(boundary - contact) <= tolerance
    return {
        "status": "full_contact" if complete else "needs_review",
        "panel_id": deck.panel_id, "z_mm": z, "boundary_mm": boundary,
        "contact_mm": contact, "unmatched_mm": abs(boundary - contact),
    }


def build_bulkheads(hull, deck_faces, chambers, overview, tolerance, *, original_support_faces=None):
    from .wall_top import camber_contact, camber_wall, upper_profile

    results, reports = [], []
    coverage = overview.hull_coverage_x_mm
    for wall in overview.watertight_bulkheads:
        x = wall.x_mm
        if not coverage[0] <= x <= coverage[1]:
            reports.append({**asdict(wall), "status": "outside_hull_coverage"})
            continue
        supporting = {
            owner: next(((deck, face) for deck, face in deck_faces
                         if panel_id(deck) == owner and deck.x_bounds_mm[0] <= x <= deck.x_bounds_mm[1]), None)
            for owner in (wall.lower_panel_id, wall.upper_panel_id) if owner is not None
        }
        if any(item is None for item in supporting.values()):
            raise ValueError(f"{wall.station_id} 缺少舱壁配置引用的板面。")
        upper, upper_face = supporting[wall.upper_panel_id]
        profile = upper_profile(overview, wall)
        upper_z = max(z for _, z in profile) if profile else _panel_z_at(upper, x)
        if profile:
            supports = [(deck, face) for deck, face in deck_faces
                        if panel_id(deck) == wall.upper_panel_id and deck.x_bounds_mm[0] <= x <= deck.x_bounds_mm[1]]
            # Clip the complete section by the shell, independently of the
            # trimmed width of any individual upper-deck patch.
            width = profile[-1][0] - profile[0][0]
            upper_bounds = (profile[0][0] - width, profile[-1][0] + width)
        else:
            upper_bounds = upper.y_bounds_mm
        if wall.lower_panel_id is None:
            y_bounds = upper_bounds
            result, hull_contact = build_hull_closed_bulkhead(hull, x, y_bounds, upper_z, tolerance)
            lower_z = hull_contact["bottom_z_mm"]
            status = "hull_to_upper_panel"
            contacts = {"hull": hull_contact}
        else:
            lower, lower_face = supporting[wall.lower_panel_id]
            lower_z = _panel_z_at(lower, x)
            if upper_z - lower_z <= tolerance:
                raise ValueError(f"{wall.station_id} 的水密舱壁上下标高无效。")
            y_bounds = (max(lower.y_bounds_mm[0], upper_bounds[0]),
                        min(lower.y_bounds_mm[1], upper_bounds[1]))
            result = build_watertight_bulkhead(hull, x, y_bounds, (lower_z, upper_z), tolerance)
            status = "preview_bounds"
            contacts = {"lower": _bulkhead_panel_contact(result.face, lower_face, lower, lower_z, tolerance)}
        if profile:
            result, top = camber_wall(result, x, lower_z, profile, tolerance, contacts.get("hull"))
            contacts["upper"] = camber_contact(top, supports, wall, profile, tolerance)
        else:
            contacts["upper"] = _bulkhead_panel_contact(result.face, upper_face, upper, upper_z, tolerance)
        if wall.lower_panel_id is None and contacts["upper"]["status"] != "full_contact":
            if profile:
                before = camber_contact(top, supports, wall, profile, tolerance, original_support_faces)
            else:
                original_upper = (original_support_faces or {}).get(upper.panel_id)
                if original_upper is None:
                    raise ValueError(f"{wall.station_id} 的舱壁上缘未完整贴合 {upper.panel_id}。")
                before = _bulkhead_panel_contact(result.face, original_upper, upper, upper_z, tolerance)
            if before["status"] != "full_contact":
                raise ValueError(f"{wall.station_id} 的舱壁上缘在甲板裁剪前未完整贴合 {wall.upper_panel_id}。")
            contacts["upper"]["before_deck_boundary_trim"] = before
            contacts["upper"]["reason"] = "deck_boundary_trim"
        record = {**asdict(wall), "id": f"WT-{wall.station_id}", "status": status,
                  "z_bounds_mm": [lower_z, upper_z], "y_clip_bounds_mm": y_bounds,
                  "area_mm2": result.area, "slice": asdict(result.diagnostics), "contacts": contacts,
                  "overlap_with_compartment_faces": []}
        wall_box = bounding_box(result.face, tolerance)
        for source, chamber in chambers:
            for index, face in enumerate(unique_subshapes(chamber, TopAbs_FACE), 1):
                bounds = _bounds(face)
                if (abs(bounds[0] - x) > tolerance or abs(bounds[3] - x) > tolerance
                        or wall_box.IsOut(bounding_box(face, tolerance))):
                    continue
                common = BRepAlgoAPI_Common(result.face, face)
                common.SetFuzzyValue(tolerance)
                common.SetNonDestructive(True)
                common.Build()
                if not common.IsDone() or common.HasErrors():
                    raise RuntimeError(f"{wall.station_id} 与 {source.stem} 的舱壁重叠检查失败。")
                area = sum(face_area(overlap) for overlap in unique_subshapes(common.Shape(), TopAbs_FACE))
                if area > tolerance**2:
                    record["overlap_with_compartment_faces"].append(
                        {"owner_id": source.stem, "face_index": index, "area_mm2": area})
        results.append(Component(record["id"], "watertight_bulkhead", result.face, record))
        reports.append(record)
    return tuple(results), reports
