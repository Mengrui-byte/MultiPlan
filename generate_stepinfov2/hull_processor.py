"""
船舶外壳 IGS 文件处理模块
加载 IGES 模型，提取 Y>0 半船的横剖面线，构建舱段包络线。
"""

import numpy as np
from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.TopoDS import topods
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib


def load_iges(filepath):
    """加载 IGES 文件，返回 TopoDS_Shape。"""
    reader = IGESControl_Reader()
    status = reader.ReadFile(filepath)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"无法读取 IGES 文件: {filepath}")
    reader.TransferRoots()
    return reader.OneShape()


def get_bounding_box(shape):
    """获取模型包围盒，返回 (xmin, ymin, zmin, xmax, ymax, zmax)。"""
    bbox = Bnd_Box()
    brepbndlib.Add(shape, bbox)
    return bbox.Get()


def extract_cross_section(shape, x_pos, samples_per_edge=200):
    """
    用 X=x_pos 平面切割模型，返回 Y>0 半船的 (Y, Z) 点集。
    返回 Nx2 numpy 数组，列为 [Y, Z]。
    """
    plane = gp_Pln(gp_Pnt(x_pos, 0, 0), gp_Dir(1, 0, 0))
    section = BRepAlgoAPI_Section(shape, plane)
    section.Build()
    if not section.IsDone():
        return np.empty((0, 2))

    points = []
    explorer = TopExp_Explorer(section.Shape(), TopAbs_EDGE)
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        try:
            curve = BRepAdaptor_Curve(edge)
            u0, u1 = curve.FirstParameter(), curve.LastParameter()
            for i in range(samples_per_edge + 1):
                u = u0 + (u1 - u0) * i / samples_per_edge
                p = curve.Value(u)
                if p.Y() > 1e-6:
                    points.append([p.Y(), p.Z()])
        except Exception:
            pass
        explorer.Next()

    return np.array(points) if points else np.empty((0, 2))


def get_midship_max_y(shape, samples_per_edge=200):
    """
    提取全模型 X 中点剖面，返回 (x_mid, max_y)。
    max_y 取 Y>0 半船剖面点中的最大 Y 值。
    """
    bbox = get_bounding_box(shape)
    x_mid = (bbox[0] + bbox[3]) * 0.5
    points = extract_cross_section(shape, x_mid, samples_per_edge=samples_per_edge)
    if len(points) == 0:
        raise ValueError(f"X={x_mid:.2f} 的中间剖面无有效 Y>0 数据")
    return float(x_mid), float(points[:, 0].max())


def _section_to_yz_func(section_pts, z_grid):
    """
    将截面散点转换为 Z -> max(Y) 的插值函数。
    在同一 Z 处取最大 Y（最外侧船壳点）。
    """
    y, z = section_pts[:, 0], section_pts[:, 1]
    idx = np.argsort(z)
    z, y = z[idx], y[idx]

    dz_thr = (z_grid[-1] - z_grid[0]) / len(z_grid) * 0.3
    cz, cy = [z[0]], [y[0]]
    for k in range(1, len(z)):
        if z[k] - cz[-1] < dz_thr:
            cy[-1] = max(cy[-1], y[k])
        else:
            cz.append(z[k])
            cy.append(y[k])

    cz, cy = np.array(cz), np.array(cy)
    if len(cz) < 2:
        return np.zeros_like(z_grid)

    return np.interp(z_grid, cz, cy, left=0, right=0)


def build_compartment_envelope(shape, x_start, x_end,
                               num_sections=20, z_num=500):
    """
    在舱段 [x_start, x_end] 范围内提取多个横剖面，
    构建最保守的包络线（每个 Z 高度取各截面中最小的 Y）。

    返回:
        envelope_z  : 1D 数组，Z 值（升序）
        envelope_y  : 1D 数组，对应最小包络 Y 值
        all_sections: 列表，每个元素为该截面的 Nx2 点数组
    """
    x_positions = np.linspace(x_start, x_end, max(num_sections, 2))

    all_sections = []
    for x in x_positions:
        pts = extract_cross_section(shape, x)
        if len(pts) > 0:
            all_sections.append(pts)

    if not all_sections:
        raise ValueError(f"X=[{x_start}, {x_end}] 范围内无截面数据")

    combined = np.vstack(all_sections)
    z_min, z_max = combined[:, 1].min(), combined[:, 1].max()
    z_grid = np.linspace(z_min, z_max, z_num)

    y_per_section = []
    for sec in all_sections:
        y_func = _section_to_yz_func(sec, z_grid)
        y_per_section.append(y_func)

    y_stack = np.array(y_per_section)

    y_positive = np.where(y_stack > 0, y_stack, np.inf)
    y_envelope = y_positive.min(axis=0)
    y_envelope[np.isinf(y_envelope)] = 0

    valid = y_envelope > 0
    return z_grid[valid], y_envelope[valid], all_sections
