from OCC.Core.TopExp import topexp
from OCC.Core.TopAbs import TopAbs_VERTEX
from OCC.Core.TopoDS import topods
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.BRep import BRep_Tool
from OCC.Core.gp import gp_Pnt


def _edge_vertices(edge):
    """
    Return start vertex and end vertex according to edge orientation.
    """
    v1 = topexp.FirstVertex(edge, True)
    v2 = topexp.LastVertex(edge, True)
    return v1, v2


def _vertex_point(vertex):
    return BRep_Tool.Pnt(vertex)


def _same_point(p1: gp_Pnt, p2: gp_Pnt, tol=1e-7):
    return p1.Distance(p2) <= tol


def reorder_edges_consistent(edge_list, tol=1e-3):
    """
    输入一组能够构成封闭区域的 edge，但方向可能混乱。
    输出一组几何完全相同、顺序和方向一致的新 edges，可直接构建 wire / face。

    Parameters
    ----------
    edge_list : list[TopoDS_Edge]
    tol : float

    Returns
    -------
    list[TopoDS_Edge]
    """

    if not edge_list:
        return []

    unused = list(edge_list)

    first_edge = unused.pop(0)
    new_edges = [first_edge]

    _, current_end_v = _edge_vertices(first_edge)
    current_end_p = _vertex_point(current_end_v)

    while unused:
        found = False

        for i, edge in enumerate(unused):
            start_v, end_v = _edge_vertices(edge)
            start_p = _vertex_point(start_v)
            end_p = _vertex_point(end_v)

            if _same_point(current_end_p, start_p, tol):
                new_edge = edge
                current_end_p = end_p
                found = True

            elif _same_point(current_end_p, end_p, tol):
                new_edge = topods.Edge(edge.Reversed())
                current_end_p = start_p
                found = True

            else:
                continue

            new_edges.append(new_edge)
            unused.pop(i)
            break

        if not found:
            raise ValueError("edge_list 不能形成连续闭合 wire，或 tolerance 过小")

    # 检查闭合
    first_start_v, _ = _edge_vertices(new_edges[0])
    first_start_p = _vertex_point(first_start_v)

    if not _same_point(current_end_p, first_start_p, tol):
        raise ValueError("edge_list 不能形成闭合区域")

    return new_edges


def make_face_from_unordered_edges(edge_list, tol=1e-7):
    """
    直接从方向混乱的 edge_list 构建 face。
    """

    new_edges = reorder_edges_consistent(edge_list, tol)

    wire_maker = BRepBuilderAPI_MakeWire()
    for edge in new_edges:
        wire_maker.Add(edge)

    if not wire_maker.IsDone():
        raise ValueError("构建 wire 失败")

    wire = wire_maker.Wire()

    face_maker = BRepBuilderAPI_MakeFace(wire)

    if not face_maker.IsDone():
        raise ValueError("构建 face 失败")

    return face_maker.Face(), new_edges