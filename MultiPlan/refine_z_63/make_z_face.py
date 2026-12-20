from OCC.Core.gp import gp_Pnt
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopoDS import topods, TopoDS_Compound
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

TOL = 1e-1

# ====== 基础工具 ======

def pnt_equal(p1, p2, tol=TOL):
    return p1.Distance(p2) < tol

def edge_endpoints(edge):
    curve, u1, u2 = BRep_Tool.Curve(edge)
    return curve.Value(u1), curve.Value(u2)

def edge_mid_z(edge):
    c = BRepAdaptor_Curve(edge)
    p = c.Value((c.FirstParameter() + c.LastParameter()) * 0.5)
    return round(p.Z(), 3)

def fix_edge_direction(prev_p, e):
    """如果上一条边的末端和当前边的 P2 重合，反向这条边"""
    p1, p2 = edge_endpoints(e)
    if pnt_equal(prev_p, p2):
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
        mk = BRepBuilderAPI_MakeEdge(p2, p1)
        if mk.IsDone():
            return mk.Edge()
    return e

# ====== IGES 读取 ======

def read_edges_from_iges(path):
    reader = IGESControl_Reader()
    reader.ReadFile(path)
    reader.TransferRoots()
    shape = reader.OneShape()
    edges = []
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()
    return edges

# ====== 按 Z 分组 ======

def group_edges_by_z(edges):
    z_map = {}
    for e in edges:
        z_map.setdefault(edge_mid_z(e), []).append(e)
    return z_map

# ====== 构建端点图 ======

def build_graph(edges):
    nodes = []
    node_edges = {}
    edge_nodes = {}

    def find_or_add_node(p):
        for n in nodes:
            if pnt_equal(p, n):
                return n
        nodes.append(p)
        node_edges[p] = []
        return p

    for e in edges:
        p1, p2 = edge_endpoints(e)
        n1 = find_or_add_node(p1)
        n2 = find_or_add_node(p2)
        edge_nodes[e] = (n1, n2)
        node_edges[n1].append(e)
        node_edges[n2].append(e)

    return nodes, node_edges, edge_nodes

# ====== DFS 找闭环（增强版） ======

def dfs_find_cycle(e, node_edges, edge_nodes, visited):
    """返回闭环 edges 列表"""
    stack = [(e, None, [])]
    while stack:
        edge, from_node, path = stack.pop()
        if edge in visited:
            continue
        visited.add(edge)
        path = path + [edge]

        n1, n2 = edge_nodes[edge]
        next_node = n2 if from_node is None or from_node == n1 else n1

        # 判断是否闭合
        start_nodes = edge_nodes[path[0]]
        if pnt_equal(next_node, start_nodes[0]) or pnt_equal(next_node, start_nodes[1]):
            if len(path) > 2:
                return path

        # DFS 遍历相邻边
        for ne in node_edges[next_node]:
            if ne not in visited:
                stack.append((ne, next_node, path))

    return None

# ====== 输出闭环端点 ======

def print_loop_points(loop):
    print("闭环边端点:")
    for i, e in enumerate(loop):
        p1, p2 = edge_endpoints(e)
        print(f"  Edge {i}: P1({p1.X():.3f},{p1.Y():.3f},{p1.Z():.3f}) "
              f"P2({p2.X():.3f},{p2.Y():.3f},{p2.Z():.3f})")

# ====== 提取闭环 ======

def extract_cycles(edges):
    nodes, node_edges, edge_nodes = build_graph(edges)

    visited = set()
    cycles = []

    for e in edges:
        if e in visited:
            continue
        loop = dfs_find_cycle(e, node_edges, edge_nodes, visited)
        if loop:
            cycles.append(loop)
    return cycles
def snap_edges_to_tol(edges, tol=TOL):
    points = []
    def snap(p):
        for q in points:
            if p.Distance(q) < tol:
                return gp_Pnt(q.X(), q.Y(), q.Z())
        points.append(p)
        return p
    new_edges = []
    for e in edges:
        p1, p2 = edge_endpoints(e)
        sp1, sp2 = snap(p1), snap(p2)
        if not pnt_equal(sp1, sp2):
            mk = BRepBuilderAPI_MakeEdge(sp1, sp2)
            if mk.IsDone():
                new_edges.append(mk.Edge())
    return new_edges

# ====== 主流程 ======

def make_face(input_iges, output_iges):

    edges = read_edges_from_iges(input_iges)
    z_groups = group_edges_by_z(edges)

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    face_count = 0

    for z, edges in z_groups.items():
        print(f"\n🔹 Z = {z}, 原始 edges = {len(edges)}")
        cycles = extract_cycles(edges)
        print(f"   ✅ 检测到闭环数量 = {len(cycles)}")

        for loop in cycles:
            print_loop_points(loop)  # 🔹 输出所有边端点
            mk_wire = BRepBuilderAPI_MakeWire()
            fixed_loop = snap_edges_to_tol(loop)
            for e in fixed_loop:
                mk_wire.Add(e)
            if not mk_wire.IsDone():
                print("⚠️ Wire 构建失败")
                continue
            wire = mk_wire.Wire()
            mk_face = BRepBuilderAPI_MakeFace(wire)
            if mk_face.IsDone():
                builder.Add(compound, mk_face.Face())
                face_count += 1
            else:
                print("⚠️ Face 构建失败")

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(compound)
    writer.Write(output_iges)
    print(f"\n🎉 生成封闭面 {face_count} 个 → {output_iges}")


if __name__ == "__main__":

    make_face(
        "1_z_section_faces.igs",
        "2_clean_faces.igs"
    )
