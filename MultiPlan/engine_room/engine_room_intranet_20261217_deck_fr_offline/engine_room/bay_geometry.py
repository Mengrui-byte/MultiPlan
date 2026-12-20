"""XZ linework of a fixed-Y plate. Temporary nodes never split the exported ribs."""
from collections import defaultdict
from shapely import build_area, get_parts, set_precision, union_all
from shapely.geometry import LineString, Point, box
from shapely.ops import polygonize

from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GCPnts import GCPnts_QuasiUniformDeflection
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.TopAbs import TopAbs_EDGE
from jicang.platform_compartment_linesV2 import unique_subshapes

from .confirmed_parallel import NEAR_MM


def trace_xz(edge, tol):
    curve = BRepAdaptor_Curve(edge)
    if curve.GetType() == GeomAbs_Line:
        pts = [curve.Value(t) for t in (curve.FirstParameter(), curve.LastParameter())]
    else:
        sample = GCPnts_QuasiUniformDeflection(curve, tol)
        if not sample.IsDone():
            raise ValueError("无法离散纵舱壁曲线。")
        pts = [sample.Value(i) for i in range(1, sample.NbPoints()+1)]
    return LineString([(p.X(), p.Z()) for p in pts]).simplify(tol * .25)


def wall_network(face, traces, y, tol):
    """Preserve IDs of coincident physical intersections, including shared tank walls."""
    outline = [trace_xz(e, tol) for e in unique_subshapes(face, TopAbs_EDGE)
               if not BRep_Tool.Degenerated(e)]
    plate = build_area(union_all(outline, grid_size=tol))
    if plate.is_empty or not plate.is_valid:
        raise ValueError("纵舱壁轮廓未闭合，无法识别板格。")
    grouped = {}
    for sid, kind, edge, _ in traces:
        path = trace_xz(edge, tol)
        if path.length <= tol:
            continue
        key = set_precision(path, tol).normalize().wkb
        if key not in grouped:
            grouped[key] = (path, kind, [])
        grouped[key][2].append(sid)
    refs = []
    for path, kind, sources in grouped.values():
        pts = [(x,y,z) for x,z in path.coords]
        rec = dict(endpoints_mm=[pts[0],pts[-1]], kind=kind, source_ids=sorted(set(sources)))
        if len(pts)>2:
            rec["points_mm"] = pts
        refs.append(rec)
    fixed = [item[0] for item in grouped.values()]
    # Preserve the endpoints of every source edge, including true plate corners.
    samples = {p for edge in [*outline, *fixed]
               for p in list(set_precision(edge, tol).coords)[1:-1]}
    return plate, fixed, refs, samples


def merge_spans(spans, tol):
    result = []
    for a,b in sorted(spans):
        if b-a <= tol:
            continue
        if result and a <= result[-1][1]+tol:
            result[-1] = result[-1][0], max(b,result[-1][1])
        else:
            result.append((a,b))
    return result


def subtract_span(a,b,cuts,tol):
    for lo,hi in merge_spans(cuts,tol):
        if lo > a+tol:
            yield a,min(b,lo)
        a = max(a,hi)
        if a >= b-tol:
            return
    if b > a+tol:
        yield a,b


def _sides(ring, tol, curve_samples):
    # Only real corners count. Preserve the arc length between actual junctions.
    pts = list(ring.coords)[:-1]
    corners = []
    for i,p in enumerate(pts):
        if p in curve_samples:
            continue
        if Point(p).distance(LineString([pts[i-1],pts[(i+1)%len(pts)]])) > 2*tol:
            corners.append(i)
    if len(corners)<2:
        return []
    doubled = pts+pts
    return [LineString(doubled[i:j+1]) for i,j in zip(corners,corners[1:]+[corners[0]+len(pts)])]


def small_cells(plate, fixed, lines, horizontal, tol, curve_samples=(), *, independent_sides=False):
    # The plate was built on this grid. Round coincident structural traces
    # on that same grid *before* noding. Otherwise GEOS can split two copies
    # of a shell arc at an internal sample and create a false junction.
    network = [plate.boundary, *(set_precision(p,tol) for p in fixed), *lines.values()]
    graph = union_all(network, grid_size=tol)
    # Curve samples of valence two are not structural corners.
    degree = defaultdict(int)
    for path in get_parts(graph):
        for p in (path.coords[0],path.coords[-1]):
            degree[p] += 1
    samples = {p for p in curve_samples if degree[p] < 3}
    by_level = defaultdict(list)
    for name in horizontal:
        if name in lines:
            by_level[round(lines[name].bounds[1]/tol)].append(name)
    cells = 0
    issues = []
    for cell in polygonize(graph):
        if not plate.covers(cell.representative_point()) or cell.area <= tol*tol:
            continue
        cells += 1
        for ring in (cell.exterior,*cell.interiors):
            sides = _sides(ring,tol,samples)
            if not sides:
                continue
            short = [i for i,s in enumerate(sides) if s.length < NEAR_MM-1e-8]
            if not short:
                continue
            # A short vertical or oblique edge implicates a directly adjacent
            # horizontal edge, never a remote horizontal elsewhere on the face.
            candidates = defaultdict(list)
            at_edge = defaultdict(lambda: defaultdict(list))
            for i in short:
                for j in {(i-1)%len(sides),i,(i+1)%len(sides)}:
                    lo,z,hi,top = sides[j].bounds
                    if top-z > tol or hi-lo <= tol:
                        continue
                    level = round(z/tol)
                    for key in (level-1,level,level+1):
                        for name in by_level.get(key,()):
                            x0,_,x1,_ = lines[name].bounds
                            a,b = max(lo,x0),min(hi,x1)
                            if b-a <= tol:
                                continue
                            if i!=j:
                                # Restrict the action to the side facing this short edge.
                                p = sides[i].coords[0 if j==(i-1)%len(sides) else -1][0]
                                if p<a-tol or p>b+tol:
                                    continue
                                reach = 4 * tol
                                a,b = (a,min(b,a+reach)) if abs(a-p)<abs(b-p) else (max(a,b-reach),b)
                            candidates[name].append((a,b))
                            at_edge[i][name].append((a,b))
            event = dict(kind="cell", status="pending",polygon_xz_mm=list(ring.coords)[:-1],
                         shortest_mm=min(s.length for s in sides),
                         short_edges_xz_mm=[[sides[i].coords[0],sides[i].coords[-1]] for i in short])
            # Two unrelated short sides on one polygon can each have a
            # unique owner. Never use their union as a tie on either side.
            if independent_sides and len(candidates)>1:
                for i,eligible in at_edge.items():
                    item = dict(event, shortest_mm=sides[i].length,
                                short_edges_xz_mm=[[sides[i].coords[0],sides[i].coords[-1]]])
                    if len(eligible)==1:
                        name,spans = next(iter(eligible.items()))
                        item.update(line_id=name,spans_mm=merge_spans(spans,tol))
                    else:
                        item.update(reason="ambiguous_horizontal",candidates=sorted(eligible))
                    issues.append(item)
                continue
            if len(candidates)==1:
                name,spans=next(iter(candidates.items()))
                event.update(line_id=name, spans_mm=merge_spans(spans,tol))
            else:
                event.update(reason="no_adjustable_side" if not candidates else "ambiguous_horizontal",
                             candidates=sorted(candidates))
            issues.append(event)
    return cells,issues


def parallel_issues(plate, fixed, lines, horizontal, tol):
    """Check open strips too. Clip the overlap to the visible part of each support."""
    levels = defaultdict(list)
    for s in fixed:
        a,z,b,top = s.bounds
        if top-z <= tol and b-a>tol:
            levels[round(z/tol)].append((a,b))
    obstacles = [*fixed,*lines.values()]
    for name in sorted(horizontal):
        if name not in lines:
            continue
        x0,z,x1,_ = lines[name].bounds
        for level,parts in levels.items():
            height=level*tol
            gap=abs(height-z)
            if gap <= tol or gap >= NEAR_MM-1e-8:
                continue
            low,high=sorted((z,height))
            for u,v in merge_spans(parts,tol):
                a,b=max(x0,u),min(x1,v)
                if b-a<=tol:
                    continue
                strip=box(a,low+tol,b,high-tol)
                blocked=[]
                for item in [strip.difference(plate),*(s.intersection(strip) for s in obstacles if s.intersects(strip))]:
                    for part in get_parts(item):
                        if not part.is_empty:
                            left,_,right,_=part.bounds
                            if right-left>tol:
                                blocked.append((left,right))
                for left,right in subtract_span(a,b,blocked,tol):
                    event = dict(kind="parallel",status="pending",line_id=name,gap_mm=gap,
                                 polygon_xz_mm=[(left,z),(right,z),(right,height),(left,height)],
                                 spans_mm=[(left,right)])
                    # A very short open overlap alone is inconclusive. No new fixed length limit.
                    if right-left < gap:
                        event["reason"]="short_open_overlap"
                    yield event

