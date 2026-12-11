# -*- coding: utf-8 -*-
"""
功能：
1. 读取 json 中的 yz 截面数据
2. 输入 x_list
3. 对每个 x：
    - 找到与其最接近的 yz_x 区间
    - 判断当前 y0 相对 yz_x 的位置
    - 自动选择 y1 或 y2
    - 构建关键点链
    - 构建 yz 方向折线 edge 链
4. 所有 edge 输出为 igs

环境：
pip install pythonocc-core

测试环境：
pythonocc-core 7.7+
Python 3.9+

"""

import json
import math
from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.BRep import BRep_Builder
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone


# =========================================================
# 读取 json
# =========================================================
def load_json(json_path):
    with open(json_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return data


# =========================================================
# 找到与 x 最接近的 group
# =========================================================
def find_nearest_group(data, x0):

    min_dist = float("inf")
    nearest_group = None

    for group in data:

        yz_x = group["yz_x"]

        x_min = min(yz_x)
        x_max = max(yz_x)

        # 如果 x 在区间内部
        if x_min <= x0 <= x_max:
            return group

        # 计算到边界最小距离
        dist = min(abs(x0 - x_min), abs(x0 - x_max))

        if dist < min_dist:
            min_dist = dist
            nearest_group = group

    return nearest_group


# =========================================================
# 构建关键点
# =========================================================
def build_key_points(group, x0, y0, z0):

    yz_x = group["yz_x"]

    x_min = min(yz_x)
    x_max = max(yz_x)

    sections = group["sections"]

    # -----------------------------------------------------
    # 判断使用 y1 还是 y2
    # -----------------------------------------------------
    use_y2 = False

    if x0 > x_max:
        use_y2 = True
    elif x0 < x_min:
        use_y2 = False
    elif x0 == x_max or x0 == x_min:
        if x0 < 175865:
            use_y2 = False
        else:
            use_y2 = True

    # else:
    #     # 中间区域默认采用距离较近侧
    #     if abs(y0 - x_max) < abs(y0 - x_min):
    #         use_y2 = True
    #     else:
    #         use_y2 = False

    # -----------------------------------------------------
    # sections 按 z 降序
    # -----------------------------------------------------
    sections_sorted = sorted(
        sections,
        key=lambda s: s["z"],
        reverse=True
    )

    pts = []

    # 起点
    pts.append((x0, y0, z0))

    # 后续点
    for sec in sections_sorted:

        z = sec["z"]

        y = sec["y2"] if use_y2 else sec["y1"]

        # 跳过 null
        if y is None:
            continue

        # 到 y=0 停止
        if abs(y) < 1e-6:
            pts.append((x0, y, z))
            break

        pts.append((x0, y, z))

    return pts


# =========================================================
# 点链转 edge 链
# =========================================================
def build_edges_from_points(points):

    edges = []

    for i in range(len(points) - 1):

        x1, y1, z1 = points[i]
        x2, y2, z2 = points[i + 1]

        gp1 = gp_Pnt(x1, y1, z1)
        pmid = gp_Pnt(x1, y1, z2)
        gp2 = gp_Pnt(x2, y2, z2)
        if abs(z1 - z2) > 1e-6:
            edge = BRepBuilderAPI_MakeEdge(gp1, pmid).Edge()
            edges.append(edge)
        if abs(y1 - y2) > 1e-6:
            edge = BRepBuilderAPI_MakeEdge(pmid, gp2).Edge()
            edges.append(edge)

    return edges


# =========================================================
# 输出 IGES
# =========================================================
def export_iges(all_edges, output_path):

    builder = BRep_Builder()

    compound = TopoDS_Compound()

    builder.MakeCompound(compound)

    for edge in all_edges:
        builder.Add(compound, edge)

    writer = IGESControl_Writer()

    writer.AddShape(compound)

    status = writer.Write(output_path)

    if status == IFSelect_RetDone:
        print("IGES 导出成功:", output_path)
    else:
        print("IGES 导出失败")


# =========================================================
# 主流程
# =========================================================
def main(y_max, x_list, json_path, output_igs):

    # json_path = "dk2_sections_test.json"

    # output_igs = "yz_edges.igs"

    # -----------------------------------------------------
    # 输入 x_list
    # -----------------------------------------------------
    # x_list = [
    #     1000,
    #     5000,
    #     10000,
    #     15000,
    #     20000
    # ]

    # -----------------------------------------------------
    # 起始点输入
    # -----------------------------------------------------
    y0 = y_max
    z0 = 33000

    # -----------------------------------------------------
    # 读取 json
    # -----------------------------------------------------
    data = load_json(json_path)

    all_edges = []

    # -----------------------------------------------------
    # 对每个 x 构建 edge 链
    # -----------------------------------------------------
    for x0 in x_list:

        group = find_nearest_group(data, x0)

        pts = build_key_points(group, x0, y0, z0)

        print("\n当前 x =", x0)
        print("关键点:")

        for p in pts:
            print(p)

        edges = build_edges_from_points(pts)

        all_edges.extend(edges)

    # -----------------------------------------------------
    # 导出 IGES
    # -----------------------------------------------------
    export_iges(all_edges, output_igs)


# =========================================================
# 入口
# =========================================================
if __name__ == "__main__":
    with open("FR_info.json", 'r', encoding='utf-8') as f:
        bottom_fr = json.load(f)
    print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    with open("FR_info_top.json", 'r', encoding='utf-8') as f:
        top_fr = json.load(f)
    print(f"📌 Loaded {len(top_fr)} top_fr")

    bottom_list = []   # 经过多方案数据处理计算后得出的数据，将来与多方案生成关联
    top_list = []
    for fr in bottom_fr:
        bottom_list.append(fr.get("X_sum"))
    for fr in top_fr:
        top_list.append(fr.get("X_sum"))
    bottom_list.sort()
    top_list.sort()
    # main(bottom_list)