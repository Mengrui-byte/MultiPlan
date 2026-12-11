# -*- coding: utf-8 -*-
import sys
from pathlib import Path

from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.BRep import BRep_Builder
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.gp import gp_Ax2, gp_Pnt, gp_Dir, gp_Trsf
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCC.Core.BRepBndLib import brepbndlib_Add
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCC.Core.TopoDS import TopoDS_Shape


def read_iges_shape(iges_path: str):
    """读取 IGES 文件并返回 TopoDS_Shape。"""
    reader = IGESControl_Reader()
    status = reader.ReadFile(iges_path)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"读取 IGES 文件失败: {iges_path}")

    # 将文件中的所有根实体转换为 OCC shape
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError(f"IGES 文件转换后得到空 shape: {iges_path}")
    return shape


def edge_is_in_y_ge_0(edge, tol=1e-7) -> bool:
    """
    判断 edge 是否整体位于 y >= 0。
    这里使用包围盒的 ymin 做快速判断：
    若 ymin >= -tol，则视为该 edge 位于 y>=0 区域。
    """
    box = Bnd_Box()
    brepbndlib.Add(edge, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return ymin >= -tol


def collect_edges(shape):
    """从 shape 中提取所有 Edge。"""
    edges = []
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        edges.append(edge)
        explorer.Next()
    return edges


def mirror_edge_about_xz_plane(edge):
    """
    将 edge 关于 y=0 的 XZ 平面做镜像。
    XZ 平面的法向量取 +Y 方向。
    """
    trsf = gp_Trsf()
    mirror_plane = gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0))
    trsf.SetMirror(mirror_plane)

    transformer = BRepBuilderAPI_Transform(edge, trsf, True)
    mirrored = transformer.Shape()
    return topods.Edge(mirrored)


def make_compound(shapes):
    """将多个 shape 放入一个 compound。"""
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for shp in shapes:
        builder.Add(compound, shp)
    return compound


def write_iges_shape(shape, out_path: str, unit: str = "MM"):
    """
    将 shape 写出为 IGES。
    modecr=1 表示按 BRep 模式写出，通常比默认 Face 模式更稳妥一些。
    """
    writer = IGESControl_Writer(unit, 1)
    writer.AddShape(shape)
    ok = writer.Write(out_path)
    if not ok:
        raise RuntimeError(f"写出 IGES 文件失败: {out_path}")

def bounding_box_diagonal(shape):
    """获取 shape 的包围盒"""
    box = Bnd_Box()
    brepbndlib_Add(shape, box)
    if box.IsVoid():
        raise RuntimeError("无法计算包围盒")
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return xmin, ymin, zmin, xmax, ymax, zmax

def keep_z_le_z0(shape, z0, tolerance=1e-4):
    """
    保留 shape 中 z <= z0 的部分
    方法：构造一个巨大的 Box，其 z_max = z0，与原 shape 做布尔交集
    """
    # 获取原 shape 的包围盒
    xmin, ymin, zmin, xmax, ymax, zmax = bounding_box_diagonal(shape)

    # 扩展包围盒，确保 Box 完全覆盖原几何（在 x,y 方向），z 方向只取到 z0
    margin = 1000.0  # 扩展边界，防止裁剪不完整
    large_box = BRepPrimAPI_MakeBox(
        gp_Pnt(xmin - margin, ymin - margin, zmin - margin),
        xmax - xmin + 2 * margin,
        ymax - ymin + 2 * margin,
        z0 - zmin + margin  # z 方向从 zmin 到 z0
    ).Shape()

    # 布尔交集：保留 z <= z0 的部分
    common_op = BRepAlgoAPI_Common(shape, large_box)
    common_op.SetFuzzyValue(tolerance)
    common_op.Build()
    if not common_op.IsDone():
        raise RuntimeError("布尔交集失败")
    return common_op.Shape()

def keep_z_ge_z0(shape: TopoDS_Shape, z0: float, tolerance: float = 1e-4) -> TopoDS_Shape:
    """
    保留 shape 中 z >= z0 的部分
    方法：构造一个巨大的 Box，其 z_min = z0，与原 shape 做布尔交集
    """
    # 获取原 shape 的包围盒
    xmin, ymin, zmin, xmax, ymax, zmax = bounding_box_diagonal(shape)

    # 扩展边界，确保 Box 完全覆盖
    margin = 1000.0

    # 构造 Box：从 (xmin-margin, ymin-margin, z0) 开始，向 x,y,z 正方向延伸
    large_box = BRepPrimAPI_MakeBox(
        gp_Pnt(xmin - margin, ymin - margin, z0),  # Box 起点：z = z0
        xmax - xmin + 2 * margin,                 # x 长度
        ymax - ymin + 2 * margin,                 # y 长度
        zmax - z0 + margin                        # z 长度：从 z0 到 zmax 再加 margin
    ).Shape()

    # 布尔交集：保留 z >= z0 的部分
    common_op = BRepAlgoAPI_Common(shape, large_box)
    common_op.SetFuzzyValue(tolerance)  # 处理微小间隙
    common_op.Build()
    if not common_op.IsDone():
        raise RuntimeError("布尔交集失败")
    
    return common_op.Shape()

def process_iges(in_path: str, out_path: str, z0, upper=False, tol=1e-7):
    shape = read_iges_shape(in_path)
    try:
        if upper:
            result_shape = keep_z_ge_z0(shape, z0)

        else:
            result_shape = keep_z_le_z0(shape, z0)

    except Exception as e:
        print(f"❌ 裁剪失败: {e}")
        sys.exit(1)
    all_edges = collect_edges(result_shape)

    if not all_edges:
        raise RuntimeError("输入 IGES 中未找到任何 Edge。")

    original_edges = []
    mirrored_edges = []

    for edge in all_edges:
        if edge_is_in_y_ge_0(edge, tol=tol):
            original_edges.append(edge)
            mirrored_edges.append(mirror_edge_about_xz_plane(edge))

    if not original_edges:
        raise RuntimeError("未找到满足 y>=0 的 Edge。")

    out_compound = make_compound(original_edges + mirrored_edges)
    write_iges_shape(out_compound, out_path)

    print(f"输入文件: {in_path}")
    print(f"检测到 Edge 总数: {len(all_edges)}")
    print(f"满足 y>=0 的原始 Edge 数: {len(original_edges)}")
    print(f"生成镜像 Edge 数: {len(mirrored_edges)}")
    print(f"输出文件: {out_path}")


if __name__ == "__main__":
    # if len(sys.argv) < 3:
    #     print("用法: python mirror_edges_iges.py input.igs output.igs")
    #     sys.exit(1)

    in_file = "2_step_bottom.igs"
    out_file = "7_mirror_bottom.igs"

    process_iges(in_file, out_file, 22565)