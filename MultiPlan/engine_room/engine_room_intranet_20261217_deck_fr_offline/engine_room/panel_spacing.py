"""Final pass on finite plates. All distances are actual in-plane millimetres."""

from collections import Counter, defaultdict
from dataclasses import replace

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.gp import gp_Pnt
from shapely import get_parts
from shapely.affinity import affine_transform
from shapely.geometry import LineString

from .bay_geometry import merge_spans, parallel_issues, small_cells, subtract_span
from .confirmed_rule7 import REINFORCEMENT_KIND, _rib_positions
from .edge_trim import EdgeFinisher
from .model import LineRequest, LineSegment
from .panel_plane import basis_for, exchange, intervals, network, segments
from .wall_spacing import _open_spans, _wide


def _transverse_levels(configured, fixed, refs, tol, audit):
    """Merge this face's physical, horizontal runs with the original Z schedule.

    In the ZY plane U is height. A camber slope, a vertical wall seam, or a
    point contact must never seed a horizontal run. The whole finite trace
    must be level, including any intermediate samples.
    """
    levels = []
    for z in sorted(set(configured)):
        if not levels or z-levels[-1] > tol:
            levels.append(z)
    sources = defaultdict(set)
    for path,ref in zip(fixed,refs):
        low,left,high,right = path.bounds
        if high-low > tol or right-left <= tol:
            continue
        z = (low+high)/2
        match = next((k for k in levels if max(abs(low-k),abs(high-k)) <= tol),None)
        if match is None:
            # Retain fractional support elevations without rounding to a
            # whole millimetre or splitting one level due to OCC noise.
            match = round(z,9)
            levels.append(match)
        sources[match].update(ref["source_ids"])
    audit["fill_levels_mm"] = sorted(levels)
    audit["trace_levels"] = [
        dict(z_mm=z,source_ids=sorted(ids)) for z,ids in sorted(sources.items())
    ]
    return [(f"Z{z:.12g}",z) for z in audit["fill_levels_mm"]]


def _ordinary(line, path, axes, tol):
    a,b,c,d = path.bounds
    if d-b > tol or c-a <= tol or not line.candidate:
        return False
    key = line.candidate.id
    if axes == "ZY":
        return key.startswith("Y_ORDINARY_Z-")
    if axes == "SY":
        # On these slopes even the longitudinal profiles are not parallel to X.
        return False
    return line.kind == "deck_longitudinal" or key.startswith(("Y_ORDINARY_X-", "Z_LEVEL_X-"))


def _xyz_event(event, basis, swap=False):
    result = dict(event)
    xyz = (lambda p: basis.xyz(p[1],p[0])) if swap else (lambda p: basis.xyz(*p))
    if "polygon_xz_mm" in result:
        result["polygon_mm"] = [xyz(p) for p in result.pop("polygon_xz_mm")]
    if "short_edges_xz_mm" in result:
        result["short_edges_mm"] = [[xyz(p) for p in edge] for edge in result.pop("short_edges_xz_mm")]
    return result


def _edge(a,b):
    return BRepBuilderAPI_MakeEdge(gp_Pnt(*a),gp_Pnt(*b)).Edge()


def _subtract(lines, paths, cuts, reason, basis, audit, tol):
    result = []
    for line in lines:
        if not cuts.get(line.id):
            result.append(line)
            continue
        u,v,end,_ = paths[line.id].bounds
        spans = merge_spans(((max(u,a),min(end,b)) for a,b in cuts[line.id]),tol)
        if not spans:
            result.append(line)
            continue
        for a,b in spans:
            audit["removed"].append(dict(line_id=line.id,reason=reason,
                endpoints_mm=[basis.xyz(a,v),basis.xyz(b,v)]))
        for i,(a,b) in enumerate(subtract_span(u,end,spans,tol),1):
            result.append(replace(line,id=f"{line.id}-{reason}-{i:02d}",
                                  edge=_edge(basis.xyz(a,v),basis.xyz(b,v))))
    return tuple(result)


def _crossings(v, a, b, supports, tol):
    probe = LineString([(a,v),(b,v)])
    positions = [a,b]
    for path in supports:
        if not path.intersects(probe):
            continue
        for part in get_parts(path.intersection(probe)):
            if not part.is_empty:
                positions.extend(part.bounds[::2])
    return positions


def _bay_cuts(issues, paths, ordinary, fixed, stops, transverse, tol):
    # An open partial parallel overlap is actionable even without a closed cell.
    # For a transverse wall, each Y has its own real deck / boundary crossings.
    decisions = defaultdict(set)
    for issue in issues:
        if issue.get("reason") == "short_open_overlap":
            issue.pop("reason")
        if "reason" in issue:
            continue
        name = issue["line_id"]
        left,v,right,_ = paths[name].bounds
        anchors = (_crossings(v,left,right,fixed,tol) if transverse else [left,right,*stops])
        anchors = sorted(set(anchors))
        bays = [(max(a,left),min(b,right)) for a,b in zip(anchors,anchors[1:])
                if any(min(b,right,hi)-max(a,left,lo)>tol for lo,hi in issue["spans_mm"])]
        if bays:
            issue.update(status="applied",bays_mm=bays)
            # For X runs include sister fragments in the same frame interval.
            if not transverse:
                for a,b in bays:
                    lo = max((s for s in stops if s<=a+tol), default=a)
                    hi = min((s for s in stops if s>=b-tol), default=b)
                    decisions[v].add((lo,hi))
            else:
                decisions[v].update(bays)
        else:
            issue["reason"] = "outside_supported_span"
    cuts = defaultdict(list)
    for name in ordinary:
        low,v,high,_ = paths[name].bounds
        for level,bays in decisions.items():
            if abs(level-v)<=tol:
                cuts[name].extend((a,b) for a,b in bays if min(b,high)-max(a,low)>tol)
    return cuts


def _inspect(plate, outline, fixed, paths, targets, samples, tol):
    cells,issues = small_cells(plate,fixed,paths,targets,tol,samples,independent_sides=True)
    # Include physical perimeter and retained profiles for open strips. Use all
    # lines as blockers. The original paths already supply curved outlines.
    refs = [*fixed,*outline,*(p for key,p in paths.items() if key not in targets)]
    refs.extend(segments([p for p in refs if len(p.coords)>2],tol))
    issues.extend(parallel_issues(plate,refs,paths,targets,tol))
    return cells,issues


def _remove_close(lines, basis, plate, outline, fixed, samples, stops, audit, tol):
    def snapshot(lines):
        paths = {line.id:basis.trace(line.edge,tol) for line in lines}
        ordinary = {s.id for s in lines if _ordinary(s,paths[s.id],basis.axes,tol)}
        return paths,ordinary

    paths,ordinary = snapshot(lines)
    audit["ordinary_count"] = len(ordinary)
    matches = defaultdict(list)
    for ref in segments([*fixed,*outline],tol):
        a,v,b,w = ref.bounds
        if w-v>tol or b-a<=tol:
            continue
        for key in ordinary:
            low,k,high,_ = paths[key].bounds
            if max(abs(v-k),abs(w-k))<=tol and min(high,b)-max(low,a)>tol:
                matches[key].append((a,b))
    if matches:
        lines = _subtract(lines,paths,matches,"COINCIDENT",basis,audit,tol)
        paths,ordinary = snapshot(lines)
    # Removing a run can expose another short side. Only remove material in
    # this loop. Each iteration consumes at least one finite support interval.
    while True:
        count,issues = _inspect(plate,outline,fixed,paths,ordinary,samples,tol)
        permanent = [*fixed,*(p for name,p in paths.items() if name not in ordinary)]
        cuts = _bay_cuts(issues,paths,ordinary,permanent,stops,basis.axes=="ZY",tol)
        if not audit["issues"]:
            audit["cell_count"] = count
            audit["issues"] = [_xyz_event(t,basis) for t in issues]
        else:
            audit["issues"].extend(_xyz_event(t,basis) for t in issues if t["status"]=="applied")
        prior = len(audit["removed"])
        lines = _subtract(lines,paths,cuts,"BAY",basis,audit,tol)
        if prior == len(audit["removed"]):
            return lines
        paths,ordinary = snapshot(lines)


def _proposal(host, family, face, basis, pos, u, lo, hi, name, finisher, tol):
    first,last = basis.xyz(u,lo),basis.xyz(u,hi)
    parts = finisher.finish(_edge(first,last),face,edge_direction="",line_id=name)
    if len(parts)!=1:
        return None
    edge = parts[0]
    a,b,c,d = basis.trace(edge,tol).bounds
    if max(abs(b-lo),abs(d-hi),abs(a-u),abs(c-u))>tol:
        return None
    kind = REINFORCEMENT_KIND if family in ("deck","bottom") else "compartment_stiffener"
    if basis.axes=="ZY":
        request = LineRequest(f"Z_LEVEL_Y-{pos:+.12g}",kind,"z",pos)
    else:
        request = LineRequest(name,REINFORCEMENT_KIND,"x",pos)
    return LineSegment(name,kind,edge,request,host)


def _fill(host,family,face,basis,lines,plate,outline,fixed,probes,audit,tol):
    # Treat existing rule-7 fills as provisional. Do not let their former
    # endpoints artificially shorten or partition the clear opening.
    permanent = [*fixed,*outline]
    before = {}
    keep = []
    left,_,right,_ = plate.bounds
    probes = [(label,pos,basis.coord(pos)) for label,pos in probes
              if left+tol<basis.coord(pos)<right-tol]
    for line in lines:
        path = basis.trace(line.edge,tol)
        u,a,r,b = path.bounds
        if "-R7-" in line.id and abs(r-u)<=tol and any(abs(u-x)<=tol for _,_,x in probes):
            before[line.id] = (line,u,a,b)
        else:
            permanent.append(path)
            keep.append(line)
    removed = []
    for cut in audit["removed"]:
        (a,v),(b,_) = [basis.uv(p) for p in cut["endpoints_mm"]]
        if cut["reason"]=="BAY":
            removed.append((a,v,b))
    finisher = EdgeFinisher(None,tol)
    fitted, proposals = set(), {}
    bounds = [(path,path.bounds) for path in permanent]
    for label,pos,u in probes:
        nearby = [path for path,(x,_,y,_) in bounds if x-tol<=u<=y+tol]
        sections = intervals(plate,u,tol)
        for start,end in sections:
            for lo,hi in _open_spans(u,start,end,nearby,tol):
                audit["gap_count"] += 1
                if not _wide(hi-lo):
                    continue
                reason = "BAY" if any(a+tol<u<b-tol and lo+tol<v<hi-tol for a,v,b in removed) else "GAP"
                matches = [(min(hi,b)-max(lo,a),name) for name,(_,x,a,b) in before.items()
                           if name not in fitted and abs(x-u)<=tol and min(hi,b)-max(lo,a)>tol]
                old = max(matches)[1] if matches else None
                name = old or f"{host}-SPACING-{basis.axes[1]}-{label}-{len(proposals)+1:04d}"
                record = dict(line_id=name,station_id=label,reason=reason,
                              endpoints_mm=[basis.xyz(u,lo),basis.xyz(u,hi)],length_mm=hi-lo)
                if old:
                    line,x,a,b = before[old]
                    fitted.add(old)
                    record.update(original_endpoints_mm=[basis.xyz(x,a),basis.xyz(x,b)],reason="REFIT")
                    if max(abs(lo-a),abs(hi-b))<=tol and _wide(b-a):
                        record.update(endpoints_mm=record["original_endpoints_mm"],length_mm=b-a)
                        proposals[name] = (line,record)
                        continue
                new_line = _proposal(host,family,face,basis,pos,u,lo,hi,name,finisher,tol)
                if new_line is None:
                    audit["clip_review"].append(record)
                    continue
                proposals[name] = (new_line,record)
    audit["probe_count"] = len(probes)
    return keep,proposals,before

def _reject_conflicts(plate,outline,fixed,keep,proposals,basis,samples,tol,audit):
    # In the swapped basis every new rib is horizontal. Only those ribs may be
    # rejected here. An existing short edge elsewhere in a cell is not a veto.
    if not proposals:
        return
    area = affine_transform(plate,[0,1,1,0,0,0])
    border = [exchange(p) for p in outline]
    refs = [exchange(p) for p in fixed]
    curves = {(v,u) for u,v in samples}
    paths = {line.id:exchange(basis.trace(line.edge,tol)) for line in keep}
    paths.update({k:exchange(basis.trace(line.edge,tol)) for k,(line,_) in proposals.items()})
    while proposals:
        _,events = _inspect(area,border,refs,paths,set(proposals),curves,tol)
        invalid = {}
        for event in events:
            group = event.get("candidates",[]) or [event.get("line_id")]
            members = [k for k in group if k in proposals]
            if not members or any(k in invalid for k in members):
                continue
            # If two fills conflict, try keeping the original, then reassess.
            key = max(members,key=lambda k:("original_endpoints_mm" not in proposals[k][1],k))
            invalid[key] = event
        if not invalid:
            return
        for name,event in invalid.items():
            _,record = proposals.pop(name)
            paths.pop(name)
            audit["rejected"].append(dict(**record,conflict=_xyz_event(event,basis,True)))


def _previous_walls(previous, lines, audit, basis, tol):
    # Longitudinal walls have already been through the 300 and 1000 passes.
    # Retain their exact cut history, and put all fills through the same veto.
    audit.update(cell_count=previous["cell_count"],removed=previous["removed"],
                 probe_count=previous["ordinary_stations"],gap_count=len(previous["gap_checks"]),
                 issues=[_xyz_event(e,basis) for e in previous["issues"]])
    prepared = {r["line_id"]:r for r in previous["added"]+previous["extended"]}
    keep,proposals = [],{}
    for line in lines:
        if line.id in prepared:
            record = prepared[line.id]
        elif "-R7-" in line.id:
            u,a,_,b = basis.trace(line.edge,tol).bounds
            points = [basis.xyz(u,a),basis.xyz(u,b)]
            record = dict(line_id=line.id,reason="REFIT",endpoints_mm=points,
                          original_endpoints_mm=points,length_mm=b-a)
        else:
            keep.append(line)
            continue
        proposals[line.id] = (line,record)
    return keep,proposals


def _sync(previous,proposals,audit):
    previous["rejected"] = audit["rejected"]
    initial = {r["line_id"]:r["original_endpoints_mm"]
               for r in previous["trimmed_rule7"]+previous["extended"]}
    for record in audit["rejected"]:
        name = record["line_id"]
        if "-R7-" in name:
            ends = initial.get(name,record["endpoints_mm"])
            audit["previous_removed"].append(dict(line_id=name,original_endpoints_mm=ends,
                                                   endpoints_mm=ends,reason="rejected_300"))
    for key in ("added","extended","trimmed_rule7"):
        previous[key] = [r for r in previous[key] if r["line_id"] in proposals]
    previous["wide_fill_ids"] = [r["line_id"] for r in previous["added"]]
    previous["fill_counts"] = dict(Counter(r["reason"] for r in previous["added"]))
    rejected = {r["line_id"] for r in audit["rejected"]}
    for r in previous["gap_checks"]+previous["sites"]:
        if r.get("line_id") in rejected:
            r["status"] = "rejected_300"
    audit.update(added=previous["added"],extended=previous["extended"])


def _book_fills(proposals,before,basis,audit,tol):
    for name,(line,rec) in proposals.items():
        if name not in before:
            audit["added"].append(rec)
            continue
        _,_,a,b = before[name]
        _,lo,_,hi = basis.trace(line.edge,tol).bounds
        if lo<a-tol or hi>b+tol:
            audit["extended"].append(rec)
    # Log exactly the removed portion, including a full omission if no
    # qualifying, conflict-free replacement remains at this location.
    for name,(_,u,a,b) in before.items():
        retained = []
        for _,rec in proposals.values():
            (x,lo),(_,hi) = [basis.uv(p) for p in rec["endpoints_mm"]]
            if abs(x-u)<=tol and min(hi,b)-max(lo,a)>tol:
                retained.append((max(a,lo),min(b,hi)))
        for lo,hi in subtract_span(a,b,retained,tol):
            audit["previous_removed"].append(dict(line_id=name,
                original_endpoints_mm=[basis.xyz(u,a),basis.xyz(u,b)],
                endpoints_mm=[basis.xyz(u,lo),basis.xyz(u,hi)]))


def adjust_panel(host_id,kind,face,lines,traces,stations,strong,z_levels,tol,previous=None):
    audit = dict(id=host_id,family=kind,axes=None,removed=[],added=[],extended=[],rejected=[],
                 references=[],issues=[],remaining=[],previous_removed=[],clip_review=[],
                 gap_count=0,cell_count=0,final_cell_count=0,probe_count=0,ordinary_count=0)
    basis = basis_for(face,tol)
    if basis is None:
        audit.update(status="no_planar_basis",preserved_ids=[s.id for s in lines])
        return lines,audit
    audit.update(status="checked",axes=basis.axes)
    plate,outline,fixed,refs,samples = network(basis,face,traces,tol)
    audit["references"] = refs
    if previous is not None:
        keep,proposals = _previous_walls(previous,lines,audit,basis,tol)
    else:
        transverse = basis.axes=="ZY"
        stops = set(plate.bounds[::2])
        for label in strong:
            if label in stations:
                stops.add(basis.coord(stations[label]))
        for ref,path in zip(refs,fixed):
            if ref["kind"] in ("watertight_bulkhead","transverse_frame"):
                a,_,b,_ = path.bounds
                if abs(a-b)<=tol:
                    stops.add(a)
        lines = _remove_close(lines,basis,plate,outline,fixed,samples,sorted(stops),audit,tol)
        probes = (_transverse_levels(z_levels,fixed,refs,tol,audit) if transverse else
                  [(label,pos) for label,pos,_ in _rib_positions(stations,strong)])
        keep,proposals,before = _fill(host_id,kind,face,basis,lines,plate,outline,fixed,probes,audit,tol)
    audit["proposed_count"] = len(proposals)
    _reject_conflicts(plate,outline,fixed,keep,proposals,basis,samples,tol,audit)
    audit["accepted_count"] = len(proposals)
    if previous is not None:
        _sync(previous,proposals,audit)
    else:
        _book_fills(proposals,before,basis,audit,tol)
    final = (*keep,*(line for line,_ in proposals.values()))
    paths = {line.id:basis.trace(line.edge,tol) for line in final}
    ordinary = {line.id for line in final if _ordinary(line,paths[line.id],basis.axes,tol)}
    count,remaining = _inspect(plate,outline,fixed,paths,ordinary,samples,tol)
    audit.update(final_cell_count=count,remaining=[_xyz_event(e,basis) for e in remaining])
    if previous is not None:
        audit["ordinary_count"] = len(ordinary)
        previous.update(final_cell_count=count,remaining=remaining)
    return final,audit

