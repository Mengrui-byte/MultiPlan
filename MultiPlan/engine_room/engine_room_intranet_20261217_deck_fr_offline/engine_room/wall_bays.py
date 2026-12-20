"""Local check of X ribs on selected longitudinal bulkheads, in millimetres."""
from collections import defaultdict
from dataclasses import replace

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.gp import gp_Pnt

from .bay_geometry import (merge_spans, parallel_issues, small_cells, subtract_span,
                           trace_xz, wall_network)
from .confirmed_parallel import NEAR_MM, WIDE_MM
from .confirmed_profile_rules import _room_rules
from .wall_spacing import fill as _fill
from .profile_supports import ProfileSupports


def _ends(y, z, a, b):
    return [[a,y,z],[b,y,z]]


def _split(lines, paths, cuts, y, tol, reason, audit):
    """Subtract exact intervals in the original plane. Keep untouched OCC edges."""
    result = []
    for line in lines:
        if not cuts.get(line.id):
            result.append(line)
            continue
        x0,z,x1,_ = paths[line.id].bounds
        spans = merge_spans(((max(x0,a),min(x1,b)) for a,b in cuts[line.id]),tol)
        if not spans:
            result.append(line)
            continue
        for a,b in spans:
            audit["removed"].append(dict(line_id=line.id, reason=reason,endpoints_mm=_ends(y,z,a,b)))
        for i,(a,b) in enumerate(subtract_span(x0,x1,spans,tol),1):
            edge = BRepBuilderAPI_MakeEdge(gp_Pnt(a,y,z),gp_Pnt(b,y,z)).Edge()
            result.append(replace(line,id=f"{line.id}-{reason}-{i:02d}",edge=edge))
    return tuple(result)


def _paths(lines,tol):
    paths={line.id:trace_xz(line.edge,tol) for line in lines}
    horizontal={line.id for line in lines if line.candidate and line.candidate.axis=="z"
                and line.candidate.id.startswith("Z_LEVEL_X-")
                and paths[line.id].bounds[3]-paths[line.id].bounds[1] <= tol}
    return paths,horizontal


def _boundaries(wall,stations,strong,traces,tol):
    # Retain the actual ends of a clipped plate. Watertight walls at real
    # stations are load-bearing stops too (notably FR46, FR75 and FR93).
    lo,hi=wall.attributes["x_bounds_mm"]
    anchors={lo,hi}
    anchors.update(stations[key] for key in strong if lo<stations[key]<hi)
    for _,kind,edge,_ in traces:
        if kind=="watertight_bulkhead":
            a,_,b,_=trace_xz(edge,tol).bounds
            if b-a<=tol and lo+tol<a<hi-tol:
                anchors.add(min(stations.values(),key=lambda p:abs(p-a)))
    return sorted(anchors)


def _decide(paths,horizontal,issues,anchors,tol):
    spans=defaultdict(set)
    for issue in issues:
        if "reason" in issue:
            continue
        x0,z,x1,_=paths[issue["line_id"]].bounds
        bays=[(a,b) for a,b in zip(anchors,anchors[1:]) if
              any(min(b,hi,x1)-max(a,lo,x0)>tol for lo,hi in issue["spans_mm"])]
        if bays:
            issue.update(status="applied",bays_mm=bays)
            spans[z].update(bays)
        else:
            issue["reason"]="outside_supported_span"
    # Several fragments of the same Z run can share one strong-frame bay.
    cuts=defaultdict(list)
    for name in horizontal:
        x0,z,x1,_=paths[name].bounds
        for level,intervals in spans.items():
            if abs(z-level)<=tol:
                cuts[name].extend((a,b) for a,b in intervals if min(b,x1)-max(a,x0)>tol)
    return cuts


def _adjust(room,wall,traces,deck_traces,stations,strong,tol):
    y=wall.attributes["y_mm"]
    plate,fixed,refs,samples=wall_network(wall.shape,(*traces,*deck_traces),y,tol)
    anchors=_boundaries(wall,stations,strong,traces,tol)
    audit=dict(id=wall.id,y_mm=y,references=refs,stops_x_mm=anchors,removed=[],added=[],extended=[],sites=[])
    paths,horizontal=_paths(room.lines,tol)
    deck_cuts=defaultdict(list)
    for _,_,edge,_ in deck_traces:
        a,low,b,high=trace_xz(edge,tol).bounds
        for name in horizontal:
            x0,z,x1,_=paths[name].bounds
            if max(abs(z-low),abs(z-high))<=tol and min(b,x1)-max(a,x0)>tol:
                deck_cuts[name].append((a,b))
    lines=_split(room.lines,paths,deck_cuts,y,tol,"DECK",audit)
    paths,horizontal=_paths(lines,tol)
    count,issues=small_cells(plate,fixed,paths,horizontal,tol,samples)
    issues.extend(parallel_issues(plate,fixed,paths,horizontal,tol))
    cuts=_decide(paths,horizontal,issues,anchors,tol)
    lines=_split(lines,paths,cuts,y,tol,"BAY",audit)
    lines=_fill(wall,lines,fixed,stations,strong,tol,audit)
    final_paths,final_horizontal=_paths(lines,tol)
    final_count,remaining=small_cells(plate,fixed,final_paths,final_horizontal,tol,samples)
    remaining.extend(parallel_issues(plate,fixed,final_paths,final_horizontal,tol))
    audit.update(issues=issues,cell_count=count,final_cell_count=final_count,remaining=remaining,
                 wide_fill_ids=[s["line_id"] for s in audit["added"]
                                if s["endpoints_mm"][1][2]-s["endpoints_mm"][0][2]>WIDE_MM])
    return replace(room,lines=lines,rule_statistics=_room_rules(room,lines)),audit


def adjust_walls(rooms,selected,decks,by_host,stations,strong,tol):
    deck_supports=ProfileSupports((),[(d.case.panel_id,"deck",d.face) for d in decks],tol)
    results=[]
    report=dict(threshold_mm=NEAR_MM,fill_threshold_mm=WIDE_MM,walls=[])
    for room in rooms:
        wall=selected.get(room.id)
        if wall is not None:
            deck_traces=deck_supports.structural_traces(wall.shape,wall.id)
            room,audit=_adjust(room,wall,by_host.get(room.id,()),deck_traces,stations,strong,tol)
            report["walls"].append(audit)
            print(f"{wall.id} 板格 {audit['cell_count']}，删 {len(audit['removed'])} 段，"
                  f"补 {len(audit['added'])} 段（{audit['fill_counts']}），接长 {len(audit['extended'])} 段，"
                  f"原靠壳补筋收短 {len(audit['trimmed_rule7'])} 段、免补 {len(audit['skipped_rule7'])} 段。",flush=True)
        results.append(room)
    return tuple(results),report
