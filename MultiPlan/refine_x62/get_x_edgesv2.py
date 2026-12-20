import json
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GCPnts import GCPnts_UniformAbscissa
import math
import os

TOL = 1e-3

def read_iges_shape(path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError(f"IGES read failed, status={status}")
    reader.TransferRoots()
    return reader.OneShape()

def write_iges(shape, out_path):
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(shape)
    writer.Write(out_path)

def section_shape_by_x(shape, x):
    plane = gp_Pln(gp_Pnt(x,0,0), gp_Dir(1,0,0))
    section = BRepAlgoAPI_Section(shape, plane, False)
    section.ComputePCurveOn1(True)
    section.Approximation(False)
    section.Build()
    if not section.IsDone():
        raise RuntimeError("BRepAlgoAPI_Section failed.")
    return section.Shape()

def edge_endpoints(edge):
    exp_v = TopExp_Explorer(edge, TopAbs_VERTEX)
    vertices = []
    while exp_v.More():
        v = exp_v.Current()
        p = BRep_Tool.Pnt(v)
        vertices.append(p)
        exp_v.Next()
    return vertices[0], vertices[1]

def dist(p1, p2):
    return math.sqrt((p1.Y()-p2.Y())**2 + (p1.Z()-p2.Z())**2)

def unify_edge_endpoints(edges, tol=TOL):
    points = []
    new_edges = []
    for e in edges:
        p1, p2 = edge_endpoints(e)
        def snap(p):
            for q in points:
                if p.Distance(q) < tol:
                    return gp_Pnt(q.X(), q.Y(), q.Z())
            points.append(p)
            return p
        sp1 = snap(p1)
        sp2 = snap(p2)
        if sp1.Distance(sp2) > tol:
            new_edges.append(BRepBuilderAPI_MakeEdge(sp1, sp2).Edge())
    return new_edges

# ==== 新增：折线化 edges ====
def discretize_edge_by_length(edge, max_seg_len=50.0):
    curve = BRepAdaptor_Curve(edge)
    first = curve.FirstParameter()
    last = curve.LastParameter()
    n = max(2, int((last - first) / max_seg_len) + 1)
    sampler = GCPnts_UniformAbscissa(curve, n)
    if not sampler.IsDone():
        return [edge]
    pts = []
    for i in range(1, sampler.NbPoints() + 1):
        u = sampler.Parameter(i)
        p = curve.Value(u)
        pts.append(p)
    new_edges = []
    for p1, p2 in zip(pts[:-1], pts[1:]):
        if p1.Distance(p2) > 1e-6:
            new_edges.append(BRepBuilderAPI_MakeEdge(p1, p2).Edge())
    return new_edges

def discretize_edges(edges, max_seg_len=50.0):
    result = []
    for e in edges:
        result.extend(discretize_edge_by_length(e, max_seg_len))
    return result

def build_longest_face_from_edges(edges):
    # 先折线化
    edges = discretize_edges(edges, max_seg_len=100.0)
    # 再统一端点
    edges = unify_edge_endpoints(edges)
    return edges

def get_edge(shape_path, bottom_list, top_list, out_file_list):
    shape = read_iges_shape(shape_path)
    # for index, json_path in enumerate(json_path_list):
    #     with open(json_path, 'r', encoding='utf-8') as f:
    #         data = json.load(f)
    #     builder = BRep_Builder()
    #     all_edges = TopoDS_Compound()
    #     builder.MakeCompound(all_edges)
    #     for fr in data:
    #         x_val = fr.get("X_sum")
    #         section_shape = section_shape_by_x(shape, x_val)
    #         edges = []
    #         exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
    #         while exp.More():
    #             edges.append(exp.Current())
    #             exp.Next()
    #         if not edges:
    #             print(f"Warning: no edges at X={x_val}")
    #             continue
    #         edges = build_longest_face_from_edges(edges)
    #         for e in edges:
    #             builder.Add(all_edges, e)
    #     write_iges(all_edges, out_file_list[index])
    #     print("Edges written to", out_file_list[index])
    builder = BRep_Builder()
    all_edges = TopoDS_Compound()
    builder.MakeCompound(all_edges)
    for x_val in bottom_list:
        section_shape = section_shape_by_x(shape, x_val)
        edges = []
        exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
        while exp.More():
            edges.append(exp.Current())
            exp.Next()
        if not edges:
            print(f"Warning: no edges at X={x_val}")
            continue
        edges = build_longest_face_from_edges(edges)
        for e in edges:
            builder.Add(all_edges, e)
    write_iges(all_edges, out_file_list[0])
    print("Edges written to", out_file_list[0])
    builder_1 = BRep_Builder()
    all_edges_1 = TopoDS_Compound()
    builder.MakeCompound(all_edges_1)
    for x_val in top_list:
        section_shape = section_shape_by_x(shape, x_val)
        edges = []
        exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
        while exp.More():
            edges.append(exp.Current())
            exp.Next()
        if not edges:
            print(f"Warning: no edges at X={x_val}")
            continue
        edges = build_longest_face_from_edges(edges)
        for e in edges:
            builder.Add(all_edges_1, e)
    write_iges(all_edges_1, out_file_list[1])
    print("Edges written to", out_file_list[1])




if __name__ == "__main__":
    #　pass
    shape_path = "shape_2.igs"
    json_path_list = ["FR_info.json","FR_info_top.json"]
    out_file_list = ["3_edges_bottom_test.igs","3_edges_top_test.igs"]
    get_edge(shape_path, json_path_list, out_file_list)