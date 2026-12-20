from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepTools import breptools
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.TopoDS import topods
from OCC.Core.BOPAlgo import BOPAlgo_Splitter
from OCC.Core.TopTools import TopTools_ListOfShape
from OCC.Core.gp import gp_Pnt, gp_Vec
from collections import defaultdict, Counter

TOL = 1e-6


# =========================================================
# 基础工具
# =========================================================

def pnt_equal(p1, p2):
    return p1.Distance(p2) < TOL


def pnt_key(p):
    return (round(p.X(), 6), round(p.Y(), 6), round(p.Z(), 6))


def edge_vertices(edge):
    v1 = topexp.FirstVertex(edge)
    v2 = topexp.LastVertex(edge)
    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)
    return p1, p2


def print_point(p):
    return f"({p.X():.6f},{p.Y():.6f},{p.Z():.6f})"


def debug_edge(e, name):
    p1, p2 = edge_vertices(e)
    print(name)
    print(" start:", print_point(p1))
    print(" end  :", print_point(p2))

def get_edge_points(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    return curve.Value(first), curve.Value(last)

def point_on_edge(p, edge, tol=TOL):
    """判断点是否在edge上"""
    curve, first, last = BRep_Tool.Curve(edge)

    # 简化：用端点+距离判断（适用于直线）
    p1 = curve.Value(first)
    p2 = curve.Value(last)

    v1 = gp_Vec(p1, p)
    v2 = gp_Vec(p1, p2)

    cross = v1.Crossed(v2).Magnitude()
    if cross > tol:
        return False

    dot = v1.Dot(v2)
    if dot < -tol:
        return False

    if dot > v2.Dot(v2) + tol:
        return False

    return True

def edge_on_edge(e_small, e_big, tol=TOL):
    """判断一个edge是否完全在另一个edge上"""
    p1, p2 = get_edge_points(e_small)
    return point_on_edge(p1, e_big, tol) and point_on_edge(p2, e_big, tol)

def remove_overlap_with_splitter(edge_list1, edge_list2):
    """
    删除重叠部分
    """

    all_edges = edge_list1 + edge_list2

    # -------------------------
    # Step 1: Split
    # -------------------------
    splitter = BOPAlgo_Splitter()
    shapes = TopTools_ListOfShape()

    for e in all_edges:
        shapes.Append(e)

    splitter.SetArguments(shapes)
    splitter.Perform()

    result_shape = splitter.Shape()

    # -------------------------
    # Step 2: 收集切分后的 edge
    # -------------------------
    exp = TopExp_Explorer(result_shape, TopAbs_EDGE)

    split_edges = []
    while exp.More():
        split_edges.append(exp.Current())
        exp.Next()

    # -------------------------
    # Step 3: 判断覆盖次数
    # -------------------------
    final_edges = []

    for e in split_edges:
        count = 0

        for src in all_edges:
            if edge_on_edge(e, src):
                count += 1

            if count > 1:
                break

        # ✅ 只保留“只属于一个edge”的部分
        if count == 1:
            final_edges.append(e)

    return final_edges
# =========================================================
# Face面积
# =========================================================

def face_area(face):
    props = GProp_GProps()
    brepgprop.SurfaceProperties(face, props)
    return abs(props.Mass())


# =========================================================
# 读取IGES
# =========================================================

def read_all_faces(file):

    reader = IGESControl_Reader()

    if reader.ReadFile(file) != 1:
        raise RuntimeError("Failed to read IGES")

    reader.TransferRoots()

    shape = reader.OneShape()

    faces = []

    exp = TopExp_Explorer(shape, TopAbs_FACE)

    while exp.More():
        faces.append(topods.Face(exp.Current()))
        exp.Next()
    # 提取所有 Edges
    edges = []
    exp_edge = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp_edge.More():
        edges.append(topods.Edge(exp_edge.Current()))
        exp_edge.Next()

    print("Faces loaded:", len(faces))
    print("Edges loaded:", len(edges))

    return faces, edges

def read_edges(file):

    reader = IGESControl_Reader()

    if reader.ReadFile(file) != 1:
        raise RuntimeError("Failed to read IGES")

    reader.TransferRoots()

    shape = reader.OneShape()

    edges = []

    exp = TopExp_Explorer(shape, TopAbs_EDGE)

    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()

    print("Edges loaded:", len(edges))

    return edges


# =========================================================
# edges → chains
# =========================================================

def split_edges_to_chains(edges):

    # vertex -> edges adjacency
    vertex_edges = defaultdict(list)

    for e in edges:

        p1,p2 = edge_vertices(e)

        k1 = pnt_key(p1)
        k2 = pnt_key(p2)

        vertex_edges[k1].append(e)
        vertex_edges[k2].append(e)

    # 计算 degree
    degree = {k:len(v) for k,v in vertex_edges.items()}

    # 找端点
    endpoints = [k for k,d in degree.items() if d==1]

    chains = []

    used_edges = set()

    for ep in endpoints:

        current_vertex = ep
        chain = []

        while True:

            next_edge = None

            for e in vertex_edges[current_vertex]:

                if e not in used_edges:
                    next_edge = e
                    break

            if next_edge is None:
                break

            used_edges.add(next_edge)

            p1,p2 = edge_vertices(next_edge)

            k1 = pnt_key(p1)
            k2 = pnt_key(p2)

            if current_vertex == k1:
                chain.append(next_edge)
                current_vertex = k2
            else:
                chain.append(next_edge.Reversed())
                current_vertex = k1

        if chain:
            chains.append(chain)

    # 检查未使用 edge（可能是闭环）
    for e in edges:

        if e not in used_edges:

            chain=[e]
            used_edges.add(e)

            p1,p2 = edge_vertices(e)

            start = pnt_key(p1)
            current = pnt_key(p2)

            while current != start:

                found=False

                for ne in vertex_edges[current]:

                    if ne not in used_edges:

                        used_edges.add(ne)

                        p1,p2 = edge_vertices(ne)

                        k1 = pnt_key(p1)
                        k2 = pnt_key(p2)

                        if current==k1:
                            chain.append(ne)
                            current=k2
                        else:
                            chain.append(ne.Reversed())
                            current=k1

                        found=True
                        break

                if not found:
                    raise RuntimeError("Closed chain broken")

            chains.append(chain)

    print("Chains detected:",len(chains))

    return chains


# =========================================================
# chain匹配face
# =========================================================
def detect_chain_endpoints(chain):
    degree = defaultdict(int)
    pmap = {}
    for e in chain:
        p1,p2 = edge_vertices(e)
        k1 = pnt_key(p1)
        k2 = pnt_key(p2)
        degree[k1] += 1
        degree[k2] += 1
        pmap[k1] = p1
        pmap[k2] = p2
    endpoints = []
    for k,d in degree.items():
        if d == 1:
            endpoints.append(pmap[k])
    if len(endpoints) != 2:
        raise RuntimeError("!!!!!!")
    
    return endpoints[0], endpoints[1]
    

def chain_match_face(chain, faces):

    '''start,_ = edge_vertices(chain[0])
    _,end = edge_vertices(chain[-1])'''
    start, end = detect_chain_endpoints(chain)
    '''print("==================================================")
    print(start.X(),start.Y(),start.Z())
    print(end.X(),end.Y(),end.Z())
    print("==================================================")'''
    for face in faces:

        outer = breptools.OuterWire(face)

        exp = TopExp_Explorer(outer,TopAbs_EDGE)

        hit_s = False
        hit_e = False

        while exp.More():

            edge = topods.Edge(exp.Current())

            p1,p2 = edge_vertices(edge)
            k1 = pnt_key(p1)
            k2 = pnt_key(p2)
            if pnt_equal(start,p1) or pnt_equal(start,p2):
                hit_s = True

            if pnt_equal(end,p1) or pnt_equal(end,p2):
                hit_e = True

            exp.Next()

        if hit_s and hit_e:
            return face

    return None


# =========================================================
# face重建
# =========================================================
# ------------------------------------------------
# Shoelace polygon area
# ------------------------------------------------
def polygon_area_xy(points):

    n = len(points)

    area = 0.0

    for i in range(n):

        x1 = points[i].X()
        y1 = points[i].Y()

        x2 = points[(i+1) % n].X()
        y2 = points[(i+1) % n].Y()

        area += x1 * y2 - x2 * y1

    return abs(area) * 0.5


# ------------------------------------------------
# face面积近似计算
# ------------------------------------------------
def face_area_approx(edges):

    pts = []

    for e in edges:

        p1, p2 = edge_vertices(e)

        if len(pts) == 0:
            pts.append(p1)

        pts.append(p2)

    # 打印调试信息
    '''print("polygon vertex count:", len(pts))

    for i,p in enumerate(pts):
        print(f"p{i}: ({p.X():.6f}, {p.Y():.6f}, {p.Z():.6f})")'''

    area = polygon_area_xy(pts)

    print("approx face area:", area)

    return area

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib_Add

def get_bounding_box_area(face):
    box = Bnd_Box()
    brepbndlib_Add(face, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    # print(xmin, ymin, xmax, ymax, zmin)
    # print("####################################")
    return (xmax - xmin) * (ymax - ymin)  # xy 平面投影面积

def rebuild_face(face, chain):

    outer = breptools.OuterWire(face)

    boundary=[]

    prev_end = None

    exp = TopExp_Explorer(outer,TopAbs_EDGE)

    while exp.More():

        e = topods.Edge(exp.Current())

        p1, p2 = edge_vertices(e)

        if prev_end == None:

            boundary.append(e)
            prev_end = p2

        else:
            if pnt_equal(prev_end, p1):
                boundary.append(e)
                prev_end = p2
            else:
                e = e.Reversed()
                boundary.append(e)
                p1, p2 = edge_vertices(e)
                prev_end = p2

        exp.Next()

    start, end = detect_chain_endpoints(chain)
    if start.X() > end.X():
        turn = start
        start = end
        end = turn

    i_start = None
    i_end = None

    print("boundary edge count:",len(boundary))
    
    for i,e in enumerate(boundary):

        p1,p2=edge_vertices(e)

        if pnt_equal(start,p1):

            i_start=i
            print("start edge:",i)

            break

    n=len(boundary)

    i=(i_start+1)%n

    while i!=i_start:

        p1,p2=edge_vertices(boundary[i])

        if pnt_equal(end,p1):

            i_end=i
            print("end edge:",i)

            break

        i = (i+1)%n
    
    path1=[]
    i=i_start

    while i!=i_end:

        path1.append(boundary[i])

        i=(i+1)%n

    wire1 = BRepBuilderAPI_MakeWire()
    for e in remove_overlap_with_splitter(chain,path1):

        wire1.Add(e)

    face1 = BRepBuilderAPI_MakeFace(wire1.Wire()).Face()

    path2 = []
    i=i_end

    while i!=i_start:

        path2.append(boundary[i])

        i=(i+1)%n

    wire2 = BRepBuilderAPI_MakeWire()
    for e in remove_overlap_with_splitter(chain,path2):

        wire2.Add(e)

    face2 = BRepBuilderAPI_MakeFace(wire2.Wire()).Face()

    # area1=face_area(face1)
    # area2=face_area(face2)
    # area1 = face_area_approx(remove(chain,path1))
    # area2 = face_area_approx(remove(chain,path2))
    area1 = get_bounding_box_area(face1)
    area2 = get_bounding_box_area(face2)
    # print("face1 area:",area1)
    # print("face2 area:",area2)
    # print(start.Z())
    # return face1,face2,boundary
    

    if area1>area2:

        print("select face1")

        return face1, boundary

    else:

        print("select face2")

        return face2, boundary




# =========================================================
# 主流程
# =========================================================

def rebuild_all(step_file, edge_file, out_file):

    faces, edges_1 = read_all_faces(step_file)
    edges = read_edges(edge_file)

    chains = split_edges_to_chains(edges)

    face_used = set()

    result_faces = []

    for chain in chains:

        face = chain_match_face(chain, faces)

        if face is None:
            raise RuntimeError("Chain cannot match any face")

        print("Chain matched to face")
        # rebuild_face(face,chain)

        new_face_1, boundary = rebuild_face(face,chain)
        # edges_1 = remove(edges_1, boundary)
        result_faces.append(new_face_1)
        # result_faces.append(new_face_2)

        face_used.add(face)

    for f in faces:

        if f not in face_used:
            result_faces.append(f)

    writer = IGESControl_Writer()

    for f in result_faces:
        writer.AddShape(f)
    # for e in edges_1:
    #     writer.AddShape(e)

    writer.Write(out_file)

    print("Output written:",out_file)


# =========================================================
# main
# =========================================================

if __name__ == "__main__":

    rebuild_all(
        "2_clean_faces.igs",
        "4_z_plane.igs",
        "5_refined_z_faces.igs"
    )
    '''rebuild_all(
        "maindeck_clipped.igs",
        "z_maindeck_fix_2.igs",
        "maindeck_withztemplate.igs"
    )'''