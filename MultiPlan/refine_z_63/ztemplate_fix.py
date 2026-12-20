import math
from collections import defaultdict

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_VERTEX
from OCC.Core.TopoDS import topods, TopoDS_Compound
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace
)
from OCC.Core.ShapeFix import ShapeFix_Wire
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnSurf,GeomAPI_ProjectPointOnCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape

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
        round(p.X(), 6),
        round(p.Y(), 6),
        round(p.Z(), 6)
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

def group_faces_by_z(faces):

    groups = defaultdict(list)

    for f in faces:

        surf = BRepAdaptor_Surface(f)

        p = surf.Value(0.5, 0.5)

        z = round(p.Z(), 3)

        groups[z].append(f)

    return groups


# ==============================
# 最近点投影
# ==============================
def nearest_point_on_faces(point, faces):
    """Return the nearest point on any boundary edge of the supplied faces."""
    point_vertex_builder = BRepBuilderAPI_MakeVertex(point)
    if not point_vertex_builder.IsDone():
        raise RuntimeError("Cannot build a vertex from the input point")
    point_vertex = point_vertex_builder.Vertex()

    best_point = None
    best_distance = float("inf")

    for face in faces:
        edge_explorer = TopExp_Explorer(face, TopAbs_EDGE)
        while edge_explorer.More():
            edge = topods.Edge(edge_explorer.Current())
            distance = BRepExtrema_DistShapeShape(point_vertex, edge)

            if distance.IsDone() and distance.NbSolution() > 0:
                current_distance = distance.Value()
                if current_distance <= TOL:
                    return point
                if current_distance < best_distance:
                    best_distance = current_distance
                    best_point = distance.PointOnShape2(1)

            edge_explorer.Next()

    return best_point
# def nearest_point_on_faces(point, faces):

#     best_point = None
#     best_dist = 1e100
#     # print(point.X(),point.Y(),point.Z())
#     for f in faces:
#         edge_exp = TopExp_Explorer(f, TopAbs_EDGE)
#         while edge_exp.More():
#             e = topods.Edge(edge_exp.Current())
#             vertex_exp = TopExp_Explorer(e, TopAbs_VERTEX)
#             while vertex_exp.More():
#                 v = topods.Vertex(vertex_exp.Current())
#                 p = BRep_Tool.Pnt(v)
#                 d = point.Distance(p)
#                 if d < best_dist and d > 1e-6:
#                     best_dist = d
#                     best_point = p
#                 vertex_exp.Next()
#             edge_exp.Next()

#     # print(best_point.X(),best_point.Y(),best_point.Z())
#     return best_point


# ==============================
# 构建闭合wire
# ==============================

def build_closed_wire(chain_edges, new_edges):

    wire_builder = BRepBuilderAPI_MakeWire()

    for e in chain_edges:
        wire_builder.Add(e)

    for e in new_edges:
        wire_builder.Add(e)

    wire = wire_builder.Wire()

    fixer = ShapeFix_Wire()

    fixer.Load(wire)
    fixer.Perform()

    return fixer.Wire()


# ==============================
# 生成face
# ==============================

def build_face(wire):

    face_builder = BRepBuilderAPI_MakeFace(wire)

    if face_builder.IsDone():

        return face_builder.Face()

    return None


# ==============================
# 输出IGES
# ==============================

def write_faces(faces, filename):

    builder = BRep_Builder()

    comp = TopoDS_Compound()

    builder.MakeCompound(comp)

    for f in faces:
        builder.Add(comp, f)

    writer = IGESControl_Writer()

    writer.AddShape(comp)

    writer.Write(filename)


# ==============================
# 主处理流程
# ==============================

def build_planes(chain_file, faces_file, output_file):
    builder =  BRep_Builder()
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

    print("Grouping faces by Z...")
    face_groups = group_faces_by_z(faces)

    new_faces = []

    print("Processing chains...")

    for chain in chains:

        open_pts = find_open_points(chain)

        if len(open_pts) != 2:
            continue

        new_edges = []

        for p in open_pts:

            z = round(p.Z(), 3)

            if z not in face_groups:
                continue

            q = nearest_point_on_faces(p, face_groups[z])

            if q:
                q = gp_Pnt(q.X(),q.Y(),q.Z())
                if p.Distance(q)>1e-6:
                    e = BRepBuilderAPI_MakeEdge(p, q).Edge()

                    new_edges.append(e)

        # if len(new_edges) != 2:
        #     continue
        for e in new_edges:
            builder.Add(comp, e)
    for chain in chains:
        for e in chain:
            builder.Add(comp, e)
    '''for f in faces:
        builder.Add(comp, f)'''
    writer = IGESControl_Writer()
    writer.AddShape(comp)
    writer.Write(output_file)
        
    '''wire = build_closed_wire(chain, new_edges)

        face = build_face(wire)

        if face:
            new_faces.append(face)

    print("Generated faces:", len(new_faces))

    print("Writing IGES...")

    write_faces(new_faces, output_file)

    print("Done.")'''


# ==============================
# 程序入口
# ==============================

if __name__ == "__main__":

    # pass

    chain_file = "try_to_z_template.igs"
    faces_file = "2_clean_faces.igs"
    output_file = "4_z_plane.igs"

    build_planes(
        chain_file,
        faces_file,
        output_file
    )