import math
from collections import defaultdict

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX, TopAbs_WIRE
from OCC.Core.TopoDS import topods
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.gp import gp_Pnt

TOL = 1e-6

def distance(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def same_point(p1, p2):
    return distance(p1, p2) < TOL


def snap_point(p):
    return (
        round(p[0] / TOL) * TOL,
        round(p[1] / TOL) * TOL,
        round(p[2] / TOL) * TOL,
    )


def get_edge_vertices(edge):
    explorer = TopExp_Explorer(edge, TopAbs_VERTEX)
    pts = []

    while explorer.More():
        v = topods.Vertex(explorer.Current())
        p = BRep_Tool.Pnt(v)
        pts.append((p.X(), p.Y(), p.Z()))
        explorer.Next()

    if len(pts) < 2:
        raise RuntimeError("edge端点数量不足")

    return pts[0], pts[1]


def make_edge(p1, p2):
    if distance(p1, p2) < 1e-8:
        return None
    return BRepBuilderAPI_MakeEdge(gp_Pnt(*p1), gp_Pnt(*p2)).Edge()


def edge_direction(p1, p2):
    dx = abs(p1[0] - p2[0])
    dy = abs(p1[1] - p2[1])
    return "X" if dx > dy else "Y"


def line_intersection(p1, p2, p3, p4):
    dir1 = edge_direction(p1, p2)
    dir2 = edge_direction(p3, p4)

    p1 = snap_point(p1)
    p3 = snap_point(p3)

    if dir1 == "X" and dir2 == "Y":
        return snap_point((p3[0], p1[1], p1[2]))

    if dir1 == "Y" and dir2 == "X":
        return snap_point((p1[0], p3[1], p1[2]))

    return None


def replace_edge_end(edge, new_end, edge_source_map, edges_1):
    p1, p2 = get_edge_vertices(edge)
    new_edge = make_edge(snap_point(p1), snap_point(new_end))
    for index, e in enumerate(edges_1):
        p3, p4 = get_edge_vertices(e)
        if same_point(p1,p3) and same_point(p2,p4):
            edge_source_map[new_edge] = edge_source_map[e]
            del edge_source_map[e]
            edges_1[index]=new_edge
            if p1[0]==new_end[0]:
                edge_source_map[new_edge]["y1"]=p1[1]
                edge_source_map[new_edge]["y2"]=new_end[1]
            if p1[1]==new_end[1]:
                edge_source_map[new_edge]["x1"]=p1[0]
                edge_source_map[new_edge]["x2"]=new_end[0]

        elif same_point(p2,p3) and same_point(p1,p4):
            edge_source_map[new_edge] = edge_source_map[e]
            del edge_source_map[e]
            edges_1[index]=new_edge
            if p1[0]==new_end[0]:
                edge_source_map[new_edge]["y1"]=p1[1]
                edge_source_map[new_edge]["y2"]=new_end[1]
            if p1[1]==new_end[1]:
                edge_source_map[new_edge]["x1"]=p1[0]
                edge_source_map[new_edge]["x2"]=new_end[0]
    return make_edge(snap_point(p1), snap_point(new_end)),edges_1


def replace_edge_start(edge, new_start, edge_source_map, edges_1):
    p1, p2 = get_edge_vertices(edge)
    new_edge = make_edge(snap_point(p2), snap_point(new_start))
    for index, e in enumerate(edges_1):
        p3, p4 = get_edge_vertices(e)
        if same_point(p1,p3) and same_point(p2,p4):
            edge_source_map[new_edge] = edge_source_map[e]
            del edge_source_map[e]
            edges_1[index]=new_edge
            if p2[0]==new_start[0]:
                edge_source_map[new_edge]["y1"]=p2[1]
                edge_source_map[new_edge]["y2"]=new_start[1]
            if p2[1]==new_start[1]:
                edge_source_map[new_edge]["x1"]=p2[0]
                edge_source_map[new_edge]["x2"]=new_start[0]

        elif same_point(p2,p3) and same_point(p1,p4):
            edge_source_map[new_edge] = edge_source_map[e]
            del edge_source_map[e]
            edges_1[index]=new_edge
            if p2[0]==new_start[0]:
                edge_source_map[new_edge]["y1"]=p2[1]
                edge_source_map[new_edge]["y2"]=new_start[1]
            if p2[1]==new_start[1]:
                edge_source_map[new_edge]["x1"]=p2[0]
                edge_source_map[new_edge]["x2"]=new_start[0]
    # edge_source_map[new_end] = edge_source_map[edge]
    # if p2.X()==new_end.X():
    #     edge_source_map[new_end]["y1"]=p2.Y()
    #     edge_source_map[new_end]["y2"]=new_end.Y()
    # if p2.Y()==new_end.Y():
    #     edge_source_map[new_end]["x1"]=p2.X()
    #     edge_source_map[new_end]["x2"]=new_end.X()
    return make_edge(snap_point(new_start), snap_point(p2)), edges_1


def can_extend_to_point(edge, target):
    p1, p2 = get_edge_vertices(edge)
    d = edge_direction(p1, p2)

    p2 = snap_point(p2)
    target = snap_point(target)

    if d == "X":
        return abs(p2[1] - target[1]) < TOL

    return abs(p2[0] - target[0]) < TOL


def can_extend_back_to_point(edge, target):
    p1, p2 = get_edge_vertices(edge)
    d = edge_direction(p1, p2)

    p1 = snap_point(p1)
    target = snap_point(target)

    if d == "X":
        return abs(p1[1] - target[1]) < TOL

    return abs(p1[0] - target[0]) < TOL


def get_wire_edges(wire):
    edges = []
    explorer = TopExp_Explorer(wire, TopAbs_EDGE)

    while explorer.More():
        edges.append(topods.Edge(explorer.Current()))
        explorer.Next()

    return edges


def get_wire_endpoints(edges):
    p1, _ = get_edge_vertices(edges[0])
    _, p2 = get_edge_vertices(edges[-1])
    return snap_point(p1), snap_point(p2)


def orient_wire(edges, start_pt):
    p1, p2 = get_edge_vertices(edges[0])

    if same_point(snap_point(p1), start_pt):
        return edges

    if same_point(snap_point(p2), start_pt):
        return [e.Reversed() for e in reversed(edges)]

    raise RuntimeError("wire无法对齐")


def output_degree_one_points(edges, title="度为1的点"):
    degree = defaultdict(int)

    for e in edges:
        if e is None:
            continue

        p1, p2 = get_edge_vertices(e)
        p1 = snap_point(p1)
        p2 = snap_point(p2)

        degree[p1] += 1
        degree[p2] += 1

    degree_one_points = [p for p, d in degree.items() if d == 1]

    print("\n" + "=" * 60)
    print(title)
    print("数量:", len(degree_one_points))

    for i, p in enumerate(degree_one_points, start=1):
        print(f"{i}: X={p[0]:.10f}, Y={p[1]:.10f}, Z={p[2]:.10f}")

    print("=" * 60 + "\n")

    return degree_one_points


def connect_edges(ordered_edges, next_edges, edge_source_map, edges_1):
    last_edge = ordered_edges[-1]
    next_first = next_edges[0]

    p1, p2 = get_edge_vertices(last_edge)
    p3, p4 = get_edge_vertices(next_first)

    p2 = snap_point(p2)
    p3 = snap_point(p3)
    print(p2,p3)
    same_x = abs(p2[0] - p3[0]) < TOL
    same_y = abs(p2[1] - p3[1]) < TOL

    if same_point(p2, p3):
        return next_edges

    if not same_x and not same_y:
        inter = line_intersection(p1, p2, p3, p4)

        if inter is None:
            raise RuntimeError("x、y均不同，但两条边无法求正交交点")

        new_last, edges_1 = replace_edge_end(last_edge, inter, edge_source_map, edges_1)
        new_first, edges_1 = replace_edge_start(next_first, inter, edge_source_map, edges_1)

        if new_last is None or new_first is None:
            raise RuntimeError("延申至交点失败")

        ordered_edges[-1] = new_last
        next_edges[0] = new_first
        return next_edges

    if can_extend_to_point(last_edge, p3):
        new_last, edges_1 = replace_edge_end(last_edge, p3, edge_source_map, edges_1)
        if new_last is not None:
            ordered_edges[-1] = new_last
            return next_edges

    if can_extend_back_to_point(next_first, p2):
        new_first, edges_1 = replace_edge_start(next_first, p2, edge_source_map, edges_1)
        if new_first is not None:
            next_edges[0] = new_first
            return next_edges

    bridge = make_edge(p2, p3)
    if bridge is None:
        return next_edges

    ordered_edges.append(bridge)
    return next_edges

def build_long_chain(input_igs, output_igs, edge_source_map, edges_1):
    reader = IGESControl_Reader()
    status = reader.ReadFile(input_igs)

    if status != 1:
        raise RuntimeError("IGES文件读取失败")

    reader.TransferRoots()
    shape = reader.OneShape()

    wires = []
    explorer = TopExp_Explorer(shape, TopAbs_WIRE)

    while explorer.More():
        wires.append(topods.Wire(explorer.Current()))
        explorer.Next()

    if not wires:
        print("未检测到wire，使用edge fallback")
        explorer = TopExp_Explorer(shape, TopAbs_EDGE)
        edges = []

        while explorer.More():
            edges.append(topods.Edge(explorer.Current()))
            explorer.Next()

        wires = [edges]

    wire_data = []

    for w in wires:
        edges = w if isinstance(w, list) else get_wire_edges(w)

        if not edges:
            continue

        start, end = get_wire_endpoints(edges)

        wire_data.append({
            "edges": edges,
            "start": start,
            "end": end,
            "visited": False,
        })
    
    if not wire_data:
        raise RuntimeError("未找到有效edge或wire")

    all_original_edges = []
    for w in wire_data:
        
        all_original_edges.extend(w["edges"])

    output_degree_one_points(
        all_original_edges,
        title="拼接前度为1的点坐标"
    )

    start_pt = min([w["start"] for w in wire_data], key=lambda p: p[0])
    current = next(w for w in wire_data if same_point(w["start"], start_pt))

    ordered_edges = []

    while True:
        current["visited"] = True
        
        edges = orient_wire(current["edges"], current["start"])

        if ordered_edges:
            edges = connect_edges(ordered_edges, edges, edge_source_map, edges_1)

        ordered_edges.extend(edges)

        candidates = [w for w in wire_data if not w["visited"]]

        if not candidates:
            break

        end_pt = current["end"]
        current = min(candidates, key=lambda w: distance(end_pt, w["start"]))

    print("拼接完成，edge数量:", len(ordered_edges))

    degree_one_points = output_degree_one_points(
        ordered_edges,
        title="拼接后度为1的点坐标"
    )

    if len(degree_one_points) > 2:
        print("警告：拼接后仍存在异常断点，wire可能无法构造")
    elif len(degree_one_points) == 2:
        print("检测结果：开放长链，首尾两个端点正常")
    elif len(degree_one_points) == 0:
        print("检测结果：闭合线，无度为1的点")
    else:
        print("警告：度为1的点数量异常")

    wire_maker = BRepBuilderAPI_MakeWire()

    for i, e in enumerate(ordered_edges):
        if e is None:
            continue
        # p1,p2 = get_edge_vertices(e)

        # print(p1[0],p1[1],p1[2])
        # print(p2[0],p2[1],p2[2])

        wire_maker.Add(e)

        if not wire_maker.IsDone():
            raise RuntimeError(f"Wire构造失败，在第{i}条edge")

    wire = wire_maker.Wire()

    writer = IGESControl_Writer()
    writer.AddShape(wire)
    writer.Write(output_igs)

    print("输出完成:", output_igs)

    return wire, edge_source_map, edges_1

def build_long_chain_1(wires, output_igs):
    # reader = IGESControl_Reader()
    # status = reader.ReadFile(input_igs)

    # if status != 1:
    #     raise RuntimeError("IGES文件读取失败")

    # reader.TransferRoots()
    # shape = reader.OneShape()

    # wires = []
    # explorer = TopExp_Explorer(shape, TopAbs_WIRE)

    # while explorer.More():
    #     wires.append(topods.Wire(explorer.Current()))
    #     explorer.Next()

    # if not wires:
    #     print("未检测到wire，使用edge fallback")
    #     explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    #     edges = []

    #     while explorer.More():
    #         edges.append(topods.Edge(explorer.Current()))
    #         explorer.Next()

    #     wires = [edges]

    wire_data = []
    # print(len(wires))
    # import time
    # time.sleep(1000)
    for w in wires:
        edges = w if isinstance(w, list) else get_wire_edges(w)

        if not edges:
            continue

        start, end = get_wire_endpoints(edges)

        wire_data.append({
            "edges": edges,
            "start": start,
            "end": end,
            "visited": False,
        })
    print(len(wire_data))
    if not wire_data:
        raise RuntimeError("未找到有效edge或wire")

    all_original_edges = []
    for w in wire_data:
        # print(w["start"],w["end"])
        all_original_edges.extend(w["edges"])

    output_degree_one_points(
        all_original_edges,
        title="拼接前度为1的点坐标"
    )

    start_pt = min([w["start"] for w in wire_data], key=lambda p: p[0])
    current = next(w for w in wire_data if same_point(w["start"], start_pt))

    ordered_edges = []

    while True:
        current["visited"] = True
        # print(current["start"])
        edges = orient_wire(current["edges"], current["start"])

        if ordered_edges:
            edges = connect_edges(ordered_edges, edges)

        ordered_edges.extend(edges)

        candidates = [w for w in wire_data if not w["visited"]]

        if not candidates:
            break

        end_pt = current["end"]
        current = min(candidates, key=lambda w: distance(end_pt, w["start"]))

    print("拼接完成，edge数量:", len(ordered_edges))

    degree_one_points = output_degree_one_points(
        ordered_edges,
        title="拼接后度为1的点坐标"
    )

    if len(degree_one_points) > 2:
        print("警告：拼接后仍存在异常断点，wire可能无法构造")
    elif len(degree_one_points) == 2:
        print("检测结果：开放长链，首尾两个端点正常")
    elif len(degree_one_points) == 0:
        print("检测结果：闭合线，无度为1的点")
    else:
        print("警告：度为1的点数量异常")

    wire_maker = BRepBuilderAPI_MakeWire()

    for i, e in enumerate(ordered_edges):
        if e is None:
            continue
        # p1,p2 = get_edge_vertices(e)

        # print(p1[0],p1[1],p1[2])
        # print(p2[0],p2[1],p2[2])

        wire_maker.Add(e)

        if not wire_maker.IsDone():
            raise RuntimeError(f"Wire构造失败，在第{i}条edge")

    wire = wire_maker.Wire()

    writer = IGESControl_Writer()
    writer.AddShape(wire)
    writer.Write(output_igs)

    print("输出完成:", output_igs)

    return wire


if __name__ == "__main__":
    build_long_chain("IBE_fore_all.igs", "output_3.igs")