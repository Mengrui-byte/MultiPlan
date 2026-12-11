# extract_faces_multi_plane_bfs.py

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopoDS import topods, TopoDS_Compound
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeEdge
)
from OCC.Core.BRep import BRep_Builder
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape

import os
import sys
import math
from collections import defaultdict, deque

from sort_edge import reorder_edges_consistent


# =========================
# 基础工具函数
# =========================

def point_distance(p1, p2):
    return (
        (p1[0] - p2[0]) ** 2 +
        (p1[1] - p2[1]) ** 2 +
        (p1[2] - p2[2]) ** 2
    ) ** 0.5


def is_same_tuple_point(p1, p2, tol=1e-5):
    return point_distance(p1, p2) < tol


def read_edges_from_shape(shape, tol=1e-5):
    """从 TopoDS_Shape 中提取所有边，返回 (edge_occ, start, end) 列表"""
    edges = []
    exp = TopExp_Explorer(shape, TopAbs_EDGE)

    while exp.More():
        edge = topods.Edge(exp.Current())
        curve = BRepAdaptor_Curve(edge)

        start_p = curve.Value(curve.FirstParameter())
        end_p = curve.Value(curve.LastParameter())

        start_t = (start_p.X(), start_p.Y(), start_p.Z())
        end_t = (end_p.X(), end_p.Y(), end_p.Z())

        edges.append((edge, start_t, end_t))
        exp.Next()

    return edges


def read_edges_from_igs(filename):
    """读取 IGS 文件并返回边列表"""
    if not os.path.exists(filename):
        raise FileNotFoundError(f"文件不存在: {filename}")

    reader = IGESControl_Reader()
    status = reader.ReadFile(filename)

    if status != 1:
        raise RuntimeError(f"IGES 读取失败: {filename}")

    reader.TransferRoots()
    shape = reader.Shape()

    return read_edges_from_shape(shape)


def group_edges_by_x(edges, tol=1e-5):
    """按 x 值分组 edges"""
    groups = defaultdict(list)

    for edge_occ, start, end in edges:
        x_key = round(start[0], 6)
        groups[x_key].append((edge_occ, start, end))

    return groups


def edge_end_tuple(edge):
    curve = BRepAdaptor_Curve(edge)

    p1 = curve.Value(curve.FirstParameter())
    p2 = curve.Value(curve.LastParameter())

    return (
        (p1.X(), p1.Y(), p1.Z()),
        (p2.X(), p2.Y(), p2.Z())
    )


def make_edge_from_points(p1, p2, tol=1e-6):
    if point_distance(p1, p2) < tol:
        return None

    return BRepBuilderAPI_MakeEdge(
        gp_Pnt(*p1),
        gp_Pnt(*p2)
    ).Edge()


# =========================
# 有限射线求交
# =========================

def make_ray_segment(start_point, direction, length=1e6):
    """用有限线段代替无限直线，避免误交"""
    p1 = gp_Pnt(*start_point)

    p2 = gp_Pnt(
        start_point[0] + direction[0] * length,
        start_point[1] + direction[1] * length,
        start_point[2] + direction[2] * length
    )

    return BRepBuilderAPI_MakeEdge(p1, p2).Edge()


def extend_and_find_intersection(start_point, direction, target_edges_occ, tol=1e-2):
    """
    从 start_point 沿 direction 做有限长度延伸，
    用距离法寻找与目标边的交点
    """
    ray_edge = make_ray_segment(start_point, direction)

    min_dist = float("inf")
    result = None

    for i, occ_edge in enumerate(target_edges_occ):
        dist_algo = BRepExtrema_DistShapeShape(ray_edge, occ_edge)
        dist_algo.SetDeflection(tol)

        if dist_algo.Perform():
            d = dist_algo.Value()

            if d < min_dist and d < tol:
                p1 = dist_algo.PointOnShape1(1)
                p2 = dist_algo.PointOnShape2(1)

                # 判断交点是否在延伸方向前方
                vx = p1.X() - start_point[0]
                vy = p1.Y() - start_point[1]
                vz = p1.Z() - start_point[2]

                dot = (
                    vx * direction[0] +
                    vy * direction[1] +
                    vz * direction[2]
                )

                if dot >= -tol:
                    min_dist = d
                    result = (p2.X(), p2.Y(), p2.Z()), occ_edge, i

    if result:
        print(f"✅ 找到交点（距离法）: {result[0]}，距离 = {min_dist:.6f}")
        return result

    print("❌ 无交点（距离法）")
    return None, None, -1


# =========================
# 切割边
# =========================

def split_edge_at_point(edge_occ, split_point, tol=1e-5):
    curve_adaptor = BRepAdaptor_Curve(edge_occ)

    start_u = curve_adaptor.FirstParameter()
    end_u = curve_adaptor.LastParameter()

    projector = GeomAPI_ProjectPointOnCurve(
        gp_Pnt(*split_point),
        curve_adaptor.Curve().Curve(),
        start_u,
        end_u
    )

    if not projector.NbPoints():
        return [edge_occ]

    param = projector.LowerDistanceParameter()

    if param <= start_u + tol:
        return [edge_occ]

    if param >= end_u - tol:
        return [edge_occ]

    edge1 = BRepBuilderAPI_MakeEdge(
        curve_adaptor.Curve().Curve(),
        start_u,
        param
    ).Edge()

    edge2 = BRepBuilderAPI_MakeEdge(
        curve_adaptor.Curve().Curve(),
        param,
        end_u
    ).Edge()

    if not edge1.IsNull() and not edge2.IsNull():
        return [edge1, edge2]

    return [edge_occ]


# =========================
# BFS 替代递归 DFS
# =========================

def point_key(p, tol=1e-3):
    return (
        round(p[0] / tol),
        round(p[1] / tol),
        round(p[2] / tol)
    )


def find_path_bfs(edges, start_point, end_point, tol=1e-3):
    """
    非递归 BFS，在外壳边中寻找 start_point 到 end_point 的路径
    返回 [(edge, reversed_flag, from_pt, to_pt), ...]
    """
    graph = defaultdict(list)

    for edge in edges:
        p1, p2 = edge_end_tuple(edge)

        k1 = point_key(p1, tol)
        k2 = point_key(p2, tol)

        graph[k1].append((k2, edge, False, p1, p2))
        graph[k2].append((k1, edge, True, p2, p1))

    start_key = point_key(start_point, tol)
    end_key = point_key(end_point, tol)

    q = deque([start_key])
    visited = {start_key}
    parent = {}

    while q:
        cur = q.popleft()

        if cur == end_key:
            break

        for nxt, edge, reversed_flag, from_pt, to_pt in graph[cur]:
            if nxt in visited:
                continue

            visited.add(nxt)
            parent[nxt] = (cur, edge, reversed_flag, from_pt, to_pt)
            q.append(nxt)

    if end_key not in visited:
        return None

    path = []
    cur = end_key

    while cur != start_key:
        prev, edge, reversed_flag, from_pt, to_pt = parent[cur]
        path.append((edge, reversed_flag, from_pt, to_pt))
        cur = prev

    path.reverse()
    return path


# =========================
# 单个 X 平面建面
# =========================

def extract_face_for_plane(x_val, outer_edges_group, step_edges_group, tol=1e-5):
    """对一个 x 平面执行闭合建面，使用 BFS 回连外壳轮廓"""
    print(f"\n=== 处理平面 x = {x_val:.3f} ===")

    outer_occ = [e for e, s, t in outer_edges_group]
    step_occ = [e for e, s, t in step_edges_group]

    if not step_occ:
        print("❌ 该平面无台阶链，跳过")
        return None, None

    # === 找台阶链起点 ===
    start_3d = None

    for s, e in [(s, t) for _, s, t in step_edges_group]:
        if abs(s[1]) < 1e-4:
            start_3d = s
            break

        if abs(e[1]) < 1e-4:
            start_3d = e
            break

    if start_3d is None:
        all_points = [p for _, s, t in step_edges_group for p in [s, t]]
        start_3d = min(all_points, key=lambda p: p[2])
        print(f"⚠️ 未找到 y≈0 点，使用最低 z 点: {start_3d}")

    # === 找台阶链终点 ===
    end_3d = None

    for s, e in [(s, t) for _, s, t in step_edges_group]:
        if abs(s[2] - 33000) < 1e-3:
            end_3d = s
            break

        if abs(e[2] - 33000) < 1e-3:
            end_3d = e
            break

    if end_3d is None:
        all_points = [p for _, s, t in step_edges_group for p in [s, t]]
        end_3d = max(all_points, key=lambda p: p[2])
        print(f"⚠️ 未找到 z≈33000 点，使用最高 z 点: {end_3d}")

    # === 延伸求交 ===
    print("🔧 从起点向 -Z 延伸...")
    z_inter, z_base_occ, z_idx = extend_and_find_intersection(
        start_3d,
        (0, 0, -1),
        outer_occ,
        tol=1e-2
    )

    if not z_inter:
        print("❌ 无法与 U 型在 -Z 方向相交")
        return None, None

    print("🔧 从终点向 +Y 延伸...")
    y_inter, y_base_occ, y_idx = extend_and_find_intersection(
        end_3d,
        (0, 1, 0),
        outer_occ,
        tol=1e-2
    )

    if not y_inter:
        print("❌ 无法与 U 型在 +Y 方向相交")
        return None, None

    # === 切割 U 型边 ===
    new_outer_occ = outer_occ[:]

    z_split_edges = split_edge_at_point(z_base_occ, z_inter)
    y_split_edges = split_edge_at_point(y_base_occ, y_inter)

    # 注意：如果两个 index 有先后关系，先替换较大的，避免索引偏移
    replacements = [
        (z_idx, z_split_edges),
        (y_idx, y_split_edges)
    ]

    replacements.sort(key=lambda x: x[0], reverse=True)

    for idx, split_edges in replacements:
        new_outer_occ[idx:idx + 1] = split_edges

    # === 构建闭合边列表 ===
    wire_builder = BRepBuilderAPI_MakeWire()
    wire_builder_1 = BRepBuilderAPI_MakeWire()
    edge_list = []

    # A. -Z 延伸段
    ext1 = make_edge_from_points(z_inter, start_3d)

    if ext1:
        wire_builder.Add(ext1)
        edge_list.append(ext1)
        print(f"  ➕ 添加: (-Z 延伸) {z_inter} → {start_3d}")
    else:
        print(f"  ❌ 无法创建 -Z 延伸段: {z_inter} → {start_3d}")

    # B. 台阶链
    for i, edge in enumerate(step_occ):
        wire_builder.Add(edge)
        edge_list.append(edge)

        p1, p2 = edge_end_tuple(edge)
        print(f"  ➕ 添加: (台阶链 {i}) {p1} → {p2}")

    # C. +Y 延伸段
    ext2 = make_edge_from_points(end_3d, y_inter)

    if ext2:
        wire_builder.Add(ext2)
        edge_list.append(ext2)
        print(f"  ➕ 添加: (+Y 延伸) {end_3d} → {y_inter}")
    else:
        print(f"  ❌ 无法创建 +Y 延伸段: {end_3d} → {y_inter}")

    # D. 使用 BFS 沿 U 型回连
    print(f"\n🔗 使用 BFS 沿 U 型回连，起点: {y_inter}，目标: {z_inter}")

    path = find_path_bfs(
        new_outer_occ,
        y_inter,
        z_inter,
        tol=1e-3
    )

    if not path:
        print(f"❌ BFS 未找到从 {y_inter} 到 {z_inter} 的闭合路径")
        print("  可尝试：增大 tol、检查外壳 edge 是否已折线化、检查端点是否 snap")
        return None, None

    print(f"✅ BFS 找到闭合路径，共 {len(path)} 段")

    for i, (e, reversed_flag, from_pt, to_pt) in enumerate(path):
        edge_to_add = make_edge_from_points(from_pt, to_pt)

        if edge_to_add:
            wire_builder.Add(edge_to_add)
            edge_list.append(edge_to_add)

            direction_text = "反向" if reversed_flag else "正向"
            print(f"  ➕ 添加 (BFS {i}, {direction_text}): {from_pt} → {to_pt}")

    # === 最终排序并建 Wire ===
    new_edge_list = reorder_edges_consistent(edge_list)

    for e in new_edge_list:
        wire_builder_1.Add(e)

    if not wire_builder_1.IsDone():
        print("❌ Wire 构建失败")
        return None, edge_list

    wire = wire_builder_1.Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()

    if face.IsNull():
        print("❌ Face 创建失败")
        return None, edge_list

    print(f"🎯 成功为 x={x_val:.3f} 创建 Face")
    return face, edge_list


# =========================
# 主函数
# =========================

def extract_face(face_file_list, step_file_list, output_file_list):
    for index, face_file in enumerate(face_file_list):
        try:
            print(f"🔍 正在读取: {face_file}")

            face_edges = read_edges_from_igs(face_file)
            step_edges = read_edges_from_igs(step_file_list[index])

            face_groups = group_edges_by_x(face_edges)
            step_groups = group_edges_by_x(step_edges)

            common_x = set(face_groups.keys()) & set(step_groups.keys())

            if not common_x:
                print("❌ 没有共同的 x 平面")
                sys.exit(1)

            print(f"📌 发现 {len(common_x)} 个共同 YZ 平面: {sorted(common_x)}")

            all_faces = []
            wires = []

            for x_val in sorted(common_x):
                face, wire = extract_face_for_plane(
                    x_val,
                    face_groups[x_val],
                    step_groups[x_val]
                )

                if face:
                    all_faces.append(face)

                if wire:
                    wires.append(wire)

            if not all_faces:
                print("❌ 未生成任何 Face")
                sys.exit(1)

            builder = BRep_Builder()
            compound = TopoDS_Compound()
            builder.MakeCompound(compound)

            for face in all_faces:
                builder.Add(compound, face)

            writer = IGESControl_Writer()
            writer.AddShape(compound)
            status = writer.Write(output_file_list[index])

            print(f"✅ 输出完成: {output_file_list[index]}, status={status}")

        except Exception as e:
            print(f"❌ 错误: {e}")
            import traceback
            traceback.print_exc()


# =========================
# 示例入口
# =========================

if __name__ == "__main__":

    # pass

    face_file_list = ["3_edges_top_test.igs", "3_edges_bottom_test.igs"]
    step_file_list = ["2_step_top.igs", "2_step_bottom.igs"]
    output_file_list = ["4_x_step_top.igs", "4_x_step_bottom.igs"]
    
    extract_face(face_file_list, step_file_list, output_file_list)