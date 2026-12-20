"""Second pass for longitudinal walls. Measure clear Z spans at ordinary stations."""

from collections import Counter
from dataclasses import replace

from OCC.Core.gp import gp_Pnt
from shapely import get_parts
from shapely.geometry import LineString

from .bay_geometry import trace_xz
from .confirmed_parallel import DISTANCE_ROUNDOFF_MM, WIDE_MM
from .confirmed_rule7 import _reinforcement_line, _rib_positions, _section_intervals
from .edge_trim import EdgeFinisher


def _wide(height):
    return height > WIDE_MM + DISTANCE_ROUNDOFF_MM


def _open_spans(x, bottom, top, paths, tol):
    """Crossings split the range, coincident verticals occupy their exact height."""
    probe = LineString([(x, bottom), (x, top)])
    blocked = []
    for path in paths:
        x0, z0, x1, z1 = path.bounds
        if x1 < x-tol or x0 > x+tol or z1 < bottom-tol or z0 > top+tol:
            continue
        if max(abs(x0-x), abs(x1-x)) <= tol:
            blocked.append((max(bottom,z0), min(top,z1)))
            continue
        for part in get_parts(path.intersection(probe)):
            if not part.is_empty:
                blocked.append(part.bounds[1::2])
    cursor = bottom
    for low, high in sorted(blocked):
        if low > cursor + tol:
            yield cursor, low
        cursor = max(cursor, high)
    if top > cursor + tol:
        yield cursor, top


def _points(x, y, lo, hi):
    return [[x,y,lo], [x,y,hi]]


def _make_rib(wall, label, x, lo, hi, finisher, tol):
    first, last = _points(x, wall.attributes["y_mm"], lo, hi)
    return _reinforcement_line(label, "compartment_stiffener", wall.shape, wall.id,
                               gp_Pnt(*first), gp_Pnt(*last), hi-lo, x, finisher, tol)


def _refit_previous(wall, station, x, line, limits, gaps, sites, finisher, tol, audit):
    """Original shell-trim fills are provisional. Recheck against final supports."""
    y = wall.attributes["y_mm"]
    low, high = limits
    spans = []
    for a,b in gaps:
        if min(high,b) - max(low,a) <= tol:
            continue
        # Only extend an endpoint if its original support was removed.
        lower, upper = max(low,a), min(high,b)
        landing = None
        for site in sites:
            z = site["z_mm"]
            if not a + tol < z < b - tol:
                continue
            if abs(low-z) <= tol:
                lower, landing = a, site
            if abs(high-z) <= tol:
                upper, landing = b, site
        spans.append((lower, upper, landing))
    original = _points(x,y,low,high)
    identity = dict(station_id=station, line_id=line.id)
    eligible = [(a,b,site) for a,b,site in spans if _wide(b-a)]
    if not eligible:
        audit["skipped_rule7"].append(dict(**identity, endpoints_mm=original, length_mm=high-low,
                                           spans_mm=[[a,b] for a,b,_ in spans]))
        return None
    # Retain the old ID on the longest valid part. The general scan below
    # will pick up any other independent open intervals at this station.
    lo,hi,landing = max(eligible, key=lambda r: r[1]-r[0])
    if max(abs(lo-low),abs(hi-high)) <= tol:
        return line
    fitted = _make_rib(wall,line.id,x,lo,hi,finisher,tol)
    if fitted is None:
        raise ValueError(f"{line.id} 无法在原板面上确定新的补筋端点。")
    record = dict(**identity, original_endpoints_mm=original, endpoints_mm=_points(x,y,lo,hi))
    if landing is not None:
        landing.update(status="extended", line_id=line.id)
        audit["extended"].append(dict(**record, source=landing["source"]))
    else:
        audit["trimmed_rule7"].append(record)
    return replace(line,edge=fitted.edge)


def fill(wall, lines, fixed, stations, strong, tol, audit):
    """Scan all final gaps, including the bottom of an otherwise untouched bay."""
    y = wall.attributes["y_mm"]
    left, right = wall.attributes.get("x_bounds_mm", (min(stations.values()),max(stations.values())))
    ribs = [(st,x) for st,x,_ in _rib_positions(stations,strong) if left+tol < x < right-tol]
    finisher = EdgeFinisher(None,tol)
    permanent = list(fixed)
    previous = {st: [] for st,_ in ribs}
    for line in lines:
        path = trace_xz(line.edge,tol)
        x0,z0,x1,z1 = path.bounds
        if "-R7-" in line.id and x1-x0 <= tol:
            key = next((st for st,x in ribs if abs(x-x0) <= tol),None)
            if key is not None:
                previous[key].append((line,(z0,z1)))
                continue
        permanent.append(path)

    revised, additions = {}, []
    audit.update(skipped_rule7=[], trimmed_rule7=[], gap_checks=[], fill_threshold_mm=WIDE_MM,
                 ordinary_stations=len(ribs))
    for station,x in ribs:
        sites = []
        for item in audit["removed"]:
            (a,_,z),(b,_,_) = item["endpoints_mm"]
            if item["reason"] == "BAY" and a+tol < x < b-tol:
                sites.append(dict(station_id=station, x_mm=x, z_mm=z,
                                  source=item["line_id"], status="occupied"))
        audit["sites"].extend(sites)
        sections = _section_intervals(wall.shape,x,(0.,1.),tol)
        if not sections:
            for site in sites:
                site.update(status="outside_host")
            continue

        # First resolve old shell fills, after all horizontal cuts are known.
        paths = list(permanent)
        for line,limits in previous[station]:
            gaps = [pair for lo,hi in sections for pair in _open_spans(x,lo,hi,paths,tol)]
            fitted = _refit_previous(wall,station,x,line,limits,gaps,sites,finisher,tol,audit)
            revised[line.id] = fitted
            if fitted is not None:
                paths.append(trace_xz(fitted.edge,tol))

        for bottom,top in sections:
            for lo,hi in _open_spans(x,bottom,top,paths,tol):
                crossed = [s for s in sites if lo+tol < s["z_mm"] < hi-tol]
                at_hull = abs(lo-sections[0][0]) <= tol
                reason = "BAY" if crossed else "HULL" if at_hull else "GAP"
                height = hi-lo
                check = dict(station_id=station, x_mm=x, z_range_mm=[lo,hi], length_mm=height,
                             reason=reason, at_hull=at_hull, status="within_limit")
                audit["gap_checks"].append(check)
                if _wide(height):
                    label = f"{wall.id}-{reason}-Z-{station}-{len(additions)+1:03d}"
                    rib = _make_rib(wall,label,x,lo,hi,finisher,tol)
                    if rib is None:
                        check["status"] = "host_clip_review"
                    else:
                        additions.append(rib)
                        check.update(status="added", line_id=label)
                        audit["added"].append(dict(line_id=label,station_id=station,reason=reason,
                            source=crossed[0]["source"] if crossed else wall.id,
                            length_mm=height, endpoints_mm=_points(x,y,lo,hi)))
                for site in crossed:
                    site.update(status=check["status"], length_mm=height)
                    if "line_id" in check:
                        site["line_id"] = check["line_id"]
    audit["fill_counts"] = dict(Counter(r["reason"] for r in audit["added"]))
    retained = [revised.get(line.id,line) for line in lines if revised.get(line.id,line) is not None]
    return (*retained,*additions)
