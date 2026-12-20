import math
from collections import defaultdict

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_VERTEX
from OCC.Core.TopoDS import topods, TopoDS_Compound
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.gp import gp_Pnt, gp_Vec
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace
)
from OCC.Core.ShapeFix import ShapeFix_Wire
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnSurf,GeomAPI_ProjectPointOnCurve


TOL = 1e-3


# ==============================
# IGES读取
# ==============================

def read_iges(filename):

    reader = IGESControl_Reader()
    status = reader.ReadFile(filename)

    if status != 1:
        raise RuntimeError("IGES read failed")

    reader.TransferRoots()

    return reader.OneShape()


# ==============================
# 提取edges
# ==============================

def extract_edges(shape):

    edges = []

    explorer = TopExp_Explorer(shape, TopAbs_EDGE)

    while explorer.More():

        edges.append(topods.Edge(explorer.Current()))
        explorer.Next()

    return edges


# ==============================
# 提取faces
# ==============================

def extract_faces(shape):

    faces = []

    explorer = TopExp_Explorer(shape, TopAbs_FACE)

    while explorer.More():

        faces.append(topods.Face(explorer.Current()))
        explorer.Next()

    return faces


# ==============================
# edge顶点
# ==============================

def get_edge_vertices(edge):

    v1 = topexp.FirstVertex(edge)
    v2 = topexp.LastVertex(edge)

    return v1, v2


def vertex_key(p):

    return (
        round(p.X(), 2),
        round(p.Y(), 2),
        round(p.Z(), 2)
    )


# ==============================
# 构建chains
# ==============================

def build_chains(edges):

    vertex_map = defaultdict(list)

    for e in edges:

        v1, v2 = get_edge_vertices(e)

        p1 = BRep_Tool.Pnt(v1)
        p2 = BRep_Tool.Pnt(v2)
        print(p1.X(),p1.Y(),p1.Z())
        print(p2.X(),p2.Y(),p2.Z())
        print("=================================")

        vertex_map[vertex_key(p1)].append(e)
        vertex_map[vertex_key(p2)].append(e)

    visited = set()
    chains = []

    for e in edges:

        if e in visited:
            continue

        stack = [e]
        chain = []

        while stack:

            ce = stack.pop()

            if ce in visited:
                continue

            visited.add(ce)
            chain.append(ce)

            v1, v2 = get_edge_vertices(ce)

            for v in [v1, v2]:

                p = BRep_Tool.Pnt(v)
                key = vertex_key(p)

                for ne in vertex_map[key]:

                    if ne not in visited:
                        stack.append(ne)

        chains.append(chain)

    return chains


# ==============================
# 找开口端点
# ==============================

def find_open_points(chain):

    counter = defaultdict(int)
    pmap = {}

    for e in chain:

        v1, v2 = get_edge_vertices(e)

        for v in [v1, v2]:

            p = BRep_Tool.Pnt(v)

            key = vertex_key(p)

            counter[key] += 1
            pmap[key] = p

    opens = []

    for k, c in counter.items():

        if c == 1:
            opens.append(pmap[k])

    return opens


# ==============================
# Z分组faces
# ==============================

def group_faces_by_normal(faces):
    """按面的法向分组，支持倾斜面"""
    groups = defaultdict(list)

    for f in faces:
        surf = BRepAdaptor_Surface(f)
        # 获取面在中心点的法向
        p, udir, vdir = gp_Pnt(), gp_Vec(), gp_Vec()
        surf.D1(0.5, 0.5, p, udir, vdir)
        norm = udir.Crossed(vdir)
        if norm.Magnitude() < TOL:
            continue
        norm.Normalize()
        # 生成法向哈希键（处理方向相反）
        nx, ny, nz = norm.X(), norm.Y(), norm.Z()
        if nx < -TOL or (abs(nx) < TOL and ny < -TOL) or (abs(nx) < TOL and abs(ny) < TOL and nz < -TOL):
            nx, ny, nz = -nx, -ny, -nz
        key = round(nx, 4), round(ny, 4), round(nz, 4)
        groups[key].append(f)

    return groups


# ==============================
# ✅ 替换 最近点投影 → 真实投影到面
# ==============================
def project_point_to_faces(point, faces):
    """将点投影到面集合，返回投影点（适配新版本 OCC）"""
    best_point = None
    best_dist = 1e100
    for f in faces:
        try:
            # ✅ 新版本：直接返回 Geom_Surface
            surf = BRep_Tool.Surface(f)
            # 但我们需要的是 Handle<Geom_Surface>
            # 直接传入 surf 即可（OCC 会自动处理）
            projector = GeomAPI_ProjectPointOnSurf(point, surf)
            if projector.NbPoints() > 0:
                p_proj = projector.NearestPoint()
                d = point.Distance(p_proj)
                if d < best_dist and d > 1e-6:
                    best_dist = d
                    best_point = p_proj
        except Exception as e:
            print(f"⚠️ 投影失败: {e}")
            continue
    return best_point
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCC.Core.BRep import BRep_Tool
from OCC.Core.gp import gp_Pnt

def point_to_face_boundary_distance(point: gp_Pnt, face) -> gp_Pnt:
    """
    给定一个与 face 共面的点，求其到 face 边界的最近点
    假设：face 只有一个外环（无内孔）
    """
    # 创建顶点
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()

    # ✅ 正确获取外环 Wire
    outer_wire = BRep_Tool.OuterWire(face)

    # 计算最短距离
    dist_shape = BRepExtrema_DistShapeShape()
    dist_shape.LoadS1(vertex)
    dist_shape.LoadS2(outer_wire)
    dist_shape.Perform()

    if not dist_shape.IsDone() or dist_shape.NbSolution() == 0:
        return None

    # 返回边界上的最近点
    return dist_shape.PointOnShape2(1)  # 1-based index

def project_point_to_faces(point, faces):
    """
    简化版：只找 face 边界上最近的顶点（端点）
    """
    from OCC.Core.TopExp import TopExp_Explorer, topexp
    from OCC.Core.TopAbs import TopAbs_EDGE
    from OCC.Core.TopoDS import topods
    from OCC.Core.BRep import BRep_Tool

    best_point = None
    best_dist = 1e100

    for f in faces:
        exp = TopExp_Explorer(f, TopAbs_EDGE)
        while exp.More():
            edge = topods.Edge(exp.Current())
            v1 = topexp.FirstVertex(edge)
            v2 = topexp.LastVertex(edge)
            p1 = BRep_Tool.Pnt(v1)
            p2 = BRep_Tool.Pnt(v2)

            for p in [p1, p2]:
                d = point.Distance(p)
                if d < best_dist and d > 1e-6:
                    best_dist = d
                    best_point = p

            exp.Next()

    return best_point


# ==============================
# 主处理流程（修改：用新函数替换旧逻辑）
# ==============================
def build_planes(chain_file, faces_file, output_file):
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)

    print("Reading IGES files...")
    chain_shape = read_iges(chain_file)
    face_shape = read_iges(faces_file)

    print("Extracting edges...")
    edges = extract_edges(chain_shape)

    print("Building chains...")
    chains = build_chains(edges)
    print("Total chains:", len(chains))

    print("Extracting faces...")
    faces = extract_faces(face_shape)

    print("Grouping faces by normal...")  # ✅ 改为法向分组
    face_groups = group_faces_by_normal(faces)
    # print(face_groups)

    print("Processing chains...")
    for chain in chains:
        open_pts = find_open_points(chain)
        if len(open_pts) != 2:
            continue

        new_edges = []
        for p in open_pts:
            # 找到最匹配法向的面组
            found = False
            for normal_key, group_faces in face_groups.items():
                # q = project_point_to_faces(p, group_faces)  # ✅ 用真实投影
                q = project_point_to_faces(p, group_faces)
                print(q.X(),q.Y(),q.Z())
                if q:
                    e = BRepBuilderAPI_MakeEdge(p, q).Edge()
                    new_edges.append(e)
                    builder.Add(comp, e)  # 立即加入输出
                    found = True
                    break
            if not found:
                print(f"⚠️ 无法为点 ({p.X():.1f},{p.Y():.1f},{p.Z():.1f}) 找到投影面")

        # 添加原始链的边
        for e in chain:
            builder.Add(comp, e)

    # 输出
    writer = IGESControl_Writer()
    writer.AddShape(comp)
    writer.Write(output_file)
    print(f"✅ 输出完成: {output_file}")



# ==============================
# 程序入口
# ==============================

if __name__ == "__main__":

    chain_file = "z_maindeck_fix.igs"
    faces_file = "maindeck_rotated.igs"
    output_file = "z_maindeck_fix_2.igs"

    build_planes(
        chain_file,
        faces_file,
        output_file
    )