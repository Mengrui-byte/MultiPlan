from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
TOL = 1e-9

def edge_points(edge):

    curve, u1, u2 = BRep_Tool.Curve(edge)

    p1 = curve.Value(u1)
    p2 = curve.Value(u2)

    return p1, p2

def axis_index(axis):
    axis = axis.lower()
    if axis == "x":
        return 0
    if axis == "y":
        return 1
    if axis == "z":
        return 2
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def axis_dir(axis):
    axis = axis.lower()
    if axis == "x":
        return gp_Dir(1.0, 0.0, 0.0)
    if axis == "y":
        return gp_Dir(0.0, 1.0, 0.0)
    if axis == "z":
        return gp_Dir(0.0, 0.0, 1.0)
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def point_coord(p, axis):
    axis = axis.lower()
    if axis == "x":
        return p.X()
    if axis == "y":
        return p.Y()
    if axis == "z":
        return p.Z()
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def make_point_on_axis_plane(axis, value):
    axis = axis.lower()
    if axis == "x":
        return gp_Pnt(value, 0.0, 0.0)
    if axis == "y":
        return gp_Pnt(0.0, value, 0.0)
    if axis == "z":
        return gp_Pnt(0.0, 0.0, value)
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def read_shape_and_faces_from_igs(igs_path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(igs_path)

    if status != IFSelect_RetDone:
        raise RuntimeError(f"IGES 读取失败: {igs_path}")

    reader.TransferRoots()
    shape = reader.OneShape()

    faces = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)

    while exp.More():
        faces.append(exp.Current())
        exp.Next()

    if not faces:
        raise RuntimeError("IGES 中未找到 face")

    return shape, faces


# def section_face_by_axis_value(face, value_axis, value):
#     """
#     用 value_axis = value 的平面切 face。
#     例如：
#     value_axis='y', value=10 表示平面 Y=10。
#     """
#     plane = gp_Pln(
#         make_point_on_axis_plane(value_axis, value),
#         axis_dir(value_axis)
#     )

#     plane_face = BRepBuilderAPI_MakeFace(plane).Face()

#     section = BRepAlgoAPI_Section(face, plane_face)
#     section.ComputePCurveOn1(True)
#     section.Approximation(True)
#     section.Build()

#     if not section.IsDone():
#         return []

#     result = section.Shape()

#     edges = []
#     exp = TopExp_Explorer(result, TopAbs_EDGE)


#     while exp.More():
#         edges.append(exp.Current())
#         exp.Next()
#     # for i in range(len(edges)):
#     #     p1,p2 = edge_points(edges[i])
#     #     print(p1.X(),p1.Y(),p1.Z())
#     #     print(p2.X(),p2.Y(),p2.Z())
#     # import time 
#     # time.sleep(1000)
#     return edges


from OCC.Core.gp import gp_Pln
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import topods
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeVertex
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape


def get_face_boundary_edges(face):
    """
    提取 face 自身的边界 edges。
    """
    boundary_edges = []

    exp = TopExp_Explorer(face, TopAbs_EDGE)

    while exp.More():
        boundary_edges.append(topods.Edge(exp.Current()))
        exp.Next()

    return boundary_edges


def point_to_edge_distance(point, edge):
    """
    计算一个 gp_Pnt 到 edge 的最小距离。
    """
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()

    dist = BRepExtrema_DistShapeShape(vertex, edge)
    dist.Perform()

    if not dist.IsDone():
        return float("inf")

    return dist.Value()


def point_on_any_boundary_edge(point, boundary_edges, tol=1e-6):
    """
    判断点是否落在任意一个 face 边界 edge 上。
    """
    for be in boundary_edges:
        if point_to_edge_distance(point, be) <= tol:
            return True

    return False


def edge_lies_on_face_boundary(edge, boundary_edges, tol=1e-6):
    """
    判断 section 得到的 edge 是否整体落在原 face 的边界上。

    注意：
    不能只判断 edge 和边界是否相交。
    因为正常截线的端点通常也会落在 face 边界上。

    所以这里采用多点采样：
    如果 edge 上多个采样点都在 face 边界上，
    才认为它是边界重合 edge。
    """

    curve, first, last = BRep_Tool.Curve(edge)

    if curve is None:
        return False

    sample_params = [
        first,
        first + (last - first) * 0.25,
        first + (last - first) * 0.50,
        first + (last - first) * 0.75,
        last
    ]

    for u in sample_params:
        p = curve.Value(u)

        if not point_on_any_boundary_edge(p, boundary_edges, tol):
            return False

    return True


def section_face_by_axis_value(face, value_axis, value, tol=1e-6):
    """
    用 value_axis = value 的平面切平面 face；曲面直接返回空列表。

    例如：
    value_axis='y', value=10 表示平面 Y=10。

    新增功能：
    如果 section 得到的 edge 整体落在原 face 的边界上，
    则认为它是台阶边界造成的多余 edge，并将其去除。
    """

    # 仅对平面 face 求交；曲面不生成交线。
    face = topods.Face(face)
    surface = BRepAdaptor_Surface(face)
    if surface.GetType() != GeomAbs_Plane:
        return []

    plane = gp_Pln(
        make_point_on_axis_plane(value_axis, value),
        axis_dir(value_axis)
    )

    plane_face = BRepBuilderAPI_MakeFace(plane).Face()

    section = BRepAlgoAPI_Section(face, plane_face)
    section.ComputePCurveOn1(True)
    section.Approximation(True)
    section.Build()

    if not section.IsDone():
        return []

    result = section.Shape()

    boundary_edges = get_face_boundary_edges(face)

    edges = []
    exp = TopExp_Explorer(result, TopAbs_EDGE)

    while exp.More():
        edge = topods.Edge(exp.Current())

        if not edge_lies_on_face_boundary(edge, boundary_edges, tol):
            edges.append(edge)

        exp.Next()

    return edges

def get_edge_points(edge):
    v1 = topexp.FirstVertex(edge)
    v2 = topexp.LastVertex(edge)

    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)

    return p1, p2


def make_edge_between_points(p1, p2):
    if p1.Distance(p2) < TOL:
        return None

    maker = BRepBuilderAPI_MakeEdge(p1, p2)

    if not maker.IsDone():
        return None

    return maker.Edge()


def edge_main_axis(edge):
    """
    判断 edge 主要沿哪个全局方向。
    返回 'x' / 'y' / 'z'
    """
    p1, p2 = get_edge_points(edge)

    dx = abs(p2.X() - p1.X())
    dy = abs(p2.Y() - p1.Y())
    dz = abs(p2.Z() - p1.Z())

    max_v = max(dx, dy, dz)

    if max_v < TOL:
        return None

    if max_v == dx:
        return "x"
    if max_v == dy:
        return "y"
    return "z"


def filter_edge_by_axis(edge, target_axis):
    """
    只保留主要方向为 target_axis 的 edge。
    """
    return edge_main_axis(edge) == target_axis.lower()


def interpolate_point_by_axis_value(p1, p2, clip_axis, clip_value):
    """
    在 p1-p2 线段上插值，求 clip_axis = clip_value 的点。
    """
    c1 = point_coord(p1, clip_axis)
    c2 = point_coord(p2, clip_axis)

    if abs(c2 - c1) < TOL:
        return None

    t = (clip_value - c1) / (c2 - c1)

    if t < -TOL or t > 1.0 + TOL:
        return None

    x = p1.X() + t * (p2.X() - p1.X())
    y = p1.Y() + t * (p2.Y() - p1.Y())
    z = p1.Z() + t * (p2.Z() - p1.Z())

    return gp_Pnt(x, y, z)


def clip_edge_by_axis(edge, clip_axis, clip_value, keep_side):
    """
    按 clip_axis = clip_value 裁剪 edge。

    keep_side:
        ">"  保留坐标大于等于 clip_value 的部分
        "<"  保留坐标小于等于 clip_value 的部分
    """
    if keep_side not in [">", "<"]:
        raise ValueError("keep_side 必须是 '>' 或 '<'")

    p1, p2 = get_edge_points(edge)

    c1 = point_coord(p1, clip_axis)
    c2 = point_coord(p2, clip_axis)

    if keep_side == ">":
        p1_keep = c1 >= clip_value - TOL
        p2_keep = c2 >= clip_value - TOL
    else:
        p1_keep = c1 <= clip_value + TOL
        p2_keep = c2 <= clip_value + TOL

    if p1_keep and p2_keep:
        return [edge]

    if not p1_keep and not p2_keep:
        return []

    p_mid = interpolate_point_by_axis_value(
        p1=p1,
        p2=p2,
        clip_axis=clip_axis,
        clip_value=clip_value
    )

    if p_mid is None:
        return []

    if p1_keep:
        new_edge = make_edge_between_points(p1, p_mid)
    else:
        new_edge = make_edge_between_points(p_mid, p2)

    return [new_edge] if new_edge is not None else []

from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
def face_edges(face):

    edges = []

    exp = TopExp_Explorer(face, TopAbs_EDGE)

    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()

    # TODO

    edge = edges[0]

    vertex_explorer = TopExp_Explorer(edge, TopAbs_VERTEX)
    if not vertex_explorer.More():
        return None

    vertex = vertex_explorer.Current()
    X_value = BRep_Tool().Pnt(vertex).Z() / 1000.0



    return edges, X_value


def generate_edges_from_faces(
    faces,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">"
):
    """
    faces:
        多个 face

    value_list:
        截面位置列表

    value_axis:
        输入 list 所属方向。
        例如 value_axis='y'，value_list=[10,20] 表示用 Y=10, Y=20 去切。

    edge_axis:
        期望生成的 edge 方向。
        例如 edge_axis='z' 表示只保留 z 向 edge。

    enable_clip:
        是否启用裁剪

    clip_value:
        裁剪值

    clip_axis:
        裁剪方向，例如 'z'

    keep_side:
        '>' 表示保留 clip_axis 坐标大于等于 clip_value 的部分
        '<' 表示保留 clip_axis 坐标小于等于 clip_value 的部分
    """
    value_axis = value_axis.lower()
    edge_axis = edge_axis.lower()

    axis_index(value_axis)
    axis_index(edge_axis)

    if enable_clip:
        if clip_axis is None:
            raise ValueError("enable_clip=True 时必须指定 clip_axis")
        if clip_value is None:
            raise ValueError("enable_clip=True 时必须指定 clip_value")
        axis_index(clip_axis)

    edge_items = []

    min_z = None
    for face in faces:
        edges, z_value = face_edges(face)
        if min_z == None:
            min_z = z_value
        else:
            min_z = min(min_z, z_value)

    for face_index, face in enumerate(faces):
        # TODO
        # 找所在Z平面
        edges, z_value = face_edges(face)
        # if z_value==min_z:
        #     continue
        for value in value_list:
            value = float(value)

            raw_edges = section_face_by_axis_value(
                face=face,
                value_axis=value_axis,
                value=value
            )
            print(len(raw_edges))

            for raw_edge in raw_edges:
                if not filter_edge_by_axis(raw_edge, edge_axis):
                    continue

                if enable_clip:
                    clipped_edges = clip_edge_by_axis(
                        edge=raw_edge,
                        clip_axis=clip_axis,
                        clip_value=float(clip_value),
                        keep_side=keep_side
                    )
                else:
                    clipped_edges = [raw_edge]

                for edge in clipped_edges:
                    #　print(len(clipped_edges))
                    edge_items.append({
                        "face_index": face_index,
                        "value_axis": value_axis,
                        "value": value,
                        "edge_axis": edge_axis,
                        "enable_clip": enable_clip,
                        "clip_axis": clip_axis,
                        "clip_value": clip_value,
                        "keep_side": keep_side,
                        "edge": edge
                    })
    return edge_items


def export_shape_and_edges_to_igs(shape, edge_items, output_path):
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    builder.Add(compound, shape)

    for item in edge_items:
        builder.Add(compound, item["edge"])

    writer = IGESControl_Writer()
    writer.AddShape(compound)

    ok = writer.Write(output_path)

    if not ok:
        raise RuntimeError("IGES 导出失败")

    print(f"IGES 导出成功: {output_path}")


def generate_edges_from_igs(
    input_igs,
    output_igs,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">"
):
    """
    总入口函数。
    """
    shape, faces = read_shape_and_faces_from_igs(input_igs)

    print(f"读取到 face 数量: {len(faces)}")

    edge_items = generate_edges_from_faces(
        faces=faces,
        value_list=value_list,
        value_axis=value_axis,
        edge_axis=edge_axis,
        enable_clip=enable_clip,
        clip_value=clip_value,
        clip_axis=clip_axis,
        keep_side=keep_side
    )

    print(f"生成 edge 数量: {len(edge_items)}")

    export_shape_and_edges_to_igs(
        shape=shape,
        edge_items=edge_items,
        output_path=output_igs
    )

    return edge_items


def print_edge_points(edge, label="edge"):
    p1, p2 = get_edge_points(edge)

    print(label)
    print(f"  start: ({p1.X():.6f}, {p1.Y():.6f}, {p1.Z():.6f})")
    print(f"  end:   ({p2.X():.6f}, {p2.Y():.6f}, {p2.Z():.6f})")

def refine_z_face(input_igs, output_igs, output_igs_1, y_stiff_list, value_axis, edge_axis):
    edge_items = generate_edges_from_igs(
        input_igs=input_igs,
        output_igs=output_igs,

        # TODO
        # Y 筋
        value_list=y_stiff_list,
        # value_list=[20000],
        value_axis=value_axis,
        edge_axis=edge_axis,
        enable_clip=False
    )

    # edge_items = generate_edges_from_igs(
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=[0, 2730.0, 5250.0, 7770.0, 10290.0, 12810.0,
    #                 15330.0, 17850.0, 20370.0, 23100.0,-2730.0, -5250.0, -7770.0, -10290.0, -12810.0,
    #                 -15330.0, -17850.0, -20370.0, -23100.0],
    #     value_axis="y",
    #     edge_axis="z",
    #     enable_clip=False
    # )

    # edge_items = generate_edges_from_igs(
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=[767,1534, 3265,4230,6160,7125, 9055,10020, 11950,12915 ,14845,15810, 17740,18705,
    #                 20635,21600, 23530,24495, 26425,27390 ,29035,29715,30395,31075],
    #     value_axis="z",
    #     edge_axis="y",
    #     enable_clip=True,
    #     clip_value=22565,
    #     clip_axis="z",
    #     keep_side=">"
    # )

    # edge_items = generate_edges_from_igs(
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=[910.0,1820.0,3570.0,4410.0,6090.0,6930.0,8610.0,9450.0,11130.0,11970.0,13650.0,14490.0,16170.0,17010.0,
    #                 18690.0,19530.0,21280.0,22190.0,23900.0,24700.0,-910.0,-1820.0,-3570.0,-4410.0,-6090.0,-6930.0,-8610.0,
    #                 -9450.0,-11130.0,-11970.0,-13650.0,-14490.0,-16170.0,-17010.0,-18690.0,-19530.0,-21280.0,-22190.0,-23900.0,-24700.0],
    #     value_axis="y",
    #     edge_axis="z",
    #     enable_clip=True,
    #     clip_value=22565,
    #     clip_axis="z",
    #     keep_side="<"
    # )

if __name__ == "__main__":
    input_igs = "机舱部分_合并.igs"
    output_igs = "fine_cangshimerge2.igs"
    output_igs_1 = "fine_2.igs"
    y_stiff_list = [0,2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23100, -2730, -5250, -7770, -10290, -12810, -15330, -17850, -20370, -23100]

    # 示例 1：
    # 用 Y=value_list 切多个 face，
    # 只保留 Z 向 edge，
    # 并按 Z=8 裁剪，只保留 Z<8 的部分。
    # edge_items = generate_edges_from_igs(
    #     input_igs=input_igs,
    #     output_igs=output_igs,
    #     value_list=[2300.0, 5195.0, 8090.0, 10985.0, 13880.0, 16775.0,
    #                19670.0, 22565.0, 25460.0, 28355.0],
    #     value_axis="z",
    #     edge_axis="y",
    #     enable_clip=False,
    #     clip_value=8.0,
    #     clip_axis="z",
    #     keep_side="<"
    # )

    # for i, item in enumerate(edge_items):
    #     label = (
    #         f"edge {i} | "
    #         f"face={item['face_index']} | "
    #         f"{item['value_axis']}={item['value']} | "
    #         f"edge_axis={item['edge_axis']}"
    #     )
    #     print_edge_points(item["edge"], label)
    refine_z_face(input_igs, output_igs, output_igs_1,y_stiff_list,value_axis='y',edge_axis='x')

    refine_z_face(output_igs, output_igs, output_igs_1,y_stiff_list,value_axis='y',edge_axis='z')

    y_stiff_list = [-22190, -21280, -19530, -18690, -17010, -16170, -14490, -13650, -11970, -11130, -9450, -8610, -6930, -6090, -4410, -3570, -1820, -910, 910, 1820, 3570, 4410, 6090, 6930, 8610, 9450, 11130, 11970, 13650, 14490, 16170, 17010, 18690, 19530, 21280, 22190]



    refine_z_face(output_igs, output_igs, output_igs_1,y_stiff_list,value_axis='y',edge_axis='x')

    # x_stiff_list = [63700, 67009, 70318, 73627]

    refine_z_face(output_igs, output_igs, output_igs_1,y_stiff_list,value_axis='y',edge_axis='z')

    # x_stiff_list = [75600,74300,73300,72300,71300,70300,69300,68300,67300,66300,65300,64300,63300,62300,61300,60300,59300,58300,57300,56300,55300,54300,53300,52300,51300,50300,49300,48300,47300,46300,45300,44300,43300,42300,41300,40300,39300,38300,37300]
    x_stiff_list = [10080, 13124, 16168, 19424, 22680, 24530, 27574, 30618, 33874, 37130, 38980, 42024, 45068, 48324, 51580, 55180, 58780, 61480, 63530, 66574, 69618, 72874, 76130, 78480]

    refine_z_face(output_igs, output_igs, output_igs_1,x_stiff_list,value_axis='x',edge_axis='z')

    refine_z_face(output_igs, output_igs, output_igs_1,x_stiff_list,value_axis='x',edge_axis='y')

    refine_z_face(output_igs, output_igs, output_igs_1,x_stiff_list,value_axis='x',edge_axis='y')

    # z_stiff_list = [5175, 6140, 7105, 8070, 9035, 10000, 10965, 11930, 12895, 13860, 14825, 15790, 16755, 17720, 18685, 19650, 20615, 21580, 22545, 23510, 24475, 25440, 26888, 28335, 30276.5625]
    z_stiff_list = [2200,2962,3724,4486,5350,6214,7078,7942,8806,9670,10534,11398,12262,13126,13990,14854,15718,16582,17446,18310,19174,20038,20902,21766,22630,]


    refine_z_face(output_igs, output_igs, output_igs_1,z_stiff_list,value_axis='z',edge_axis='x')

    # refine_z_face(output_igs, output_igs, output_igs_1,z_stiff_list,value_axis='z',edge_axis='y')

