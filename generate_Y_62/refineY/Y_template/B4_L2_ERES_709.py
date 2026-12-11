import math
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.Geom import Geom_Circle, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.GC import GC_MakeArcOfCircle
import math
import numpy as np
from OCC.Core.gp import gp_Pnt, gp_Circ, gp_Ax2, gp_Dir
from OCC.Core.GC import GC_MakeArcOfCircle
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.gp import gp_Pnt, gp_Vec
import math
from sympy import symbols, Eq, solve
import json

from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.TopoDS import topods

x_c, z_c = symbols('x_c z_c')


def point_to_list(pnt):
    """将 gp_Pnt 转为 [x, y, z]"""
    return [pnt.X() / 1000.0, pnt.Y() / 1000.0, pnt.Z() / 1000.0]

def extract_edge_info(edge):
    """提取一条边的信息：直线 or 圆弧"""
    curve = BRepAdaptor_Curve(edge)  # 获取几何曲线
    # curve = curve_handle.GetObject()

    start_param = curve.FirstParameter()
    end_param = curve.LastParameter()

    start_pnt = curve.Value(start_param)
    end_pnt = curve.Value(end_param)

    # 判断是否为直线
    if curve.GetType() == GeomAbs_Line:
        return {
            "type": "line",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt)
        }

    # 判断是否为圆
    elif curve.GetType() == GeomAbs_Circle:


        mid_param = (start_param + end_param) / 2
        mid_pnt = curve.Value(mid_param)

        mid_pnt = curve.Value((start_param+end_param)/2)

        return {
            "type": "arc",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt),
            "mid": point_to_list(mid_pnt),
        }

    else:
        # 其他类型（暂不支持）
        return {
            "type": "unknown",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt)
        }
    
def export_edges_to_iges(edges, filename="edges.igs"):
    """
    edges: list of TopoDS_Edge（直线或弧）
    """
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")

    for e in edges:
        writer.AddShape(e)

    writer.Write(filename)
    # print(f"✅ 已生成 IGES 文件：{filename}")

def make_clockwise_arc_xz(center: gp_Pnt, p_start: gp_Pnt, p_end: gp_Pnt):
    dist = p_start.Distance(p_end)
    if dist < 1e-4:
        return BRepBuilderAPI_MakeEdge(p_start, p_end).Edge()
    radius = center.Distance(p_start)
    axis = gp_Ax2(center, gp_Dir(0, 1, 0))
    circle = gp_Circ(axis, radius)
    try:
        # Sense=True results in clockwise arc in standard XZ projection looking from +Y
        arc_builder = GC_MakeArcOfCircle(circle, p_start, p_end, True)
        if arc_builder.IsDone():
            return BRepBuilderAPI_MakeEdge(arc_builder.Value()).Edge()
    except:
        pass
    return BRepBuilderAPI_MakeEdge(p_start, p_end).Edge()

def make_minor_arc_xz(center: gp_Pnt, p_start: gp_Pnt, p_end: gp_Pnt):
    radius = center.Distance(p_start)
    v1x = p_start.X() - center.X()
    v1z = p_start.Z() - center.Z()
    v2x = p_end.X() - center.X()
    v2z = p_end.Z() - center.Z()
    mid_x = v1x + v2x
    mid_z = v1z + v2z
    mid_len = math.hypot(mid_x, mid_z)
    if mid_len < 1e-9:
        return BRepBuilderAPI_MakeEdge(p_start, p_end).Edge(), radius
    p_mid = gp_Pnt(
        center.X() + radius * mid_x / mid_len,
        center.Y(),
        center.Z() + radius * mid_z / mid_len
    )
    arc = GC_MakeArcOfCircle(p_start, p_mid, p_end).Value()
    return BRepBuilderAPI_MakeEdge(arc).Edge(), radius

def make_line_circle_fillet_xz(intersection: gp_Pnt,
                               line_outer: gp_Pnt,
                               arc_center: gp_Pnt,
                               arc_next: gp_Pnt,
                               fillet_radius: float):
    arc_radius = arc_center.Distance(intersection)
    line_len = intersection.Distance(line_outer)
    if line_len <= fillet_radius:
        raise ValueError("Toe length must be larger than fillet radius")

    ux = (line_outer.X() - intersection.X()) / line_len
    uz = (line_outer.Z() - intersection.Z()) / line_len
    next_x = arc_next.X() - intersection.X()
    next_z = arc_next.Z() - intersection.Z()
    tangent_distance = arc_radius + fillet_radius
    candidates = []

    for nx, nz in [(-uz, ux), (uz, -ux)]:
        bx = intersection.X() + nx * fillet_radius - arc_center.X()
        bz = intersection.Z() + nz * fillet_radius - arc_center.Z()
        bq = 2.0 * (ux * bx + uz * bz)
        cq = bx * bx + bz * bz - tangent_distance * tangent_distance
        disc = bq * bq - 4.0 * cq
        if disc < -1e-8:
            continue
        sqrt_disc = math.sqrt(max(0.0, disc))
        for line_trim in [(-bq + sqrt_disc) / 2.0, (-bq - sqrt_disc) / 2.0]:
            if line_trim < -1e-7 or line_trim > line_len - 1e-7:
                continue
            fillet_center = gp_Pnt(
                intersection.X() + ux * line_trim + nx * fillet_radius,
                intersection.Y(),
                intersection.Z() + uz * line_trim + nz * fillet_radius
            )
            line_tangent = gp_Pnt(
                intersection.X() + ux * line_trim,
                intersection.Y(),
                intersection.Z() + uz * line_trim
            )
            arc_tangent = gp_Pnt(
                arc_center.X() + arc_radius * (fillet_center.X() - arc_center.X()) / tangent_distance,
                intersection.Y(),
                arc_center.Z() + arc_radius * (fillet_center.Z() - arc_center.Z()) / tangent_distance
            )
            arc_dir = (arc_tangent.X() - intersection.X()) * next_x + (arc_tangent.Z() - intersection.Z()) * next_z
            if arc_dir <= 1e-7:
                continue
            score = line_trim + intersection.Distance(arc_tangent)
            candidates.append((score, fillet_center, line_tangent, arc_tangent, line_trim))

    if not candidates:
        raise ValueError("Unable to construct toe fillet tangent to line and circle")
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1], candidates[0][2], candidates[0][3], candidates[0][4]

import math
from OCC.Core.gp import gp_Pnt

import math
from OCC.Core.gp import gp_Pnt


def project_point_to_line(E2: gp_Pnt, G2: gp_Pnt, C: gp_Pnt):
    """
    求点 C 在直线 E2G2 上的投影点
    """

    x1, z1 = E2.X(), E2.Z()
    x2, z2 = G2.X(), G2.Z()

    xc, zc = C.X(), C.Z()

    dx = x2 - x1
    dz = z2 - z1

    t = ((xc - x1)*dx + (zc - z1)*dz) / (dx*dx + dz*dz)

    xp = x1 + t*dx
    zp = z1 + t*dz

    return gp_Pnt(xp, C.Y(), zp), t

def line_circle_intersection(E3: gp_Pnt, G3: gp_Pnt, center: gp_Pnt, r: float, segment=True):
    """
    求直线/线段 与 圆 的交点
    
    参数
    ----------
    E3 : gp_Pnt
        直线起点
    G3 : gp_Pnt
        直线终点
    center : gp_Pnt
        圆心
    r : float
        半径
    segment : bool
        True  -> 只返回在线段上的交点
        False -> 返回无限直线交点
    
    返回
    ----------
    list[gp_Pnt]
    """

    x1, z1 = E3.X(), E3.Z()
    x2, z2 = G3.X(), G3.Z()

    cx, cz = center.X(), center.Z()

    dx = x2 - x1
    dz = z2 - z1

    # 二次方程参数
    A = dx*dx + dz*dz
    B = 2 * (dx*(x1 - cx) + dz*(z1 - cz))
    C = (x1 - cx)**2 + (z1 - cz)**2 - r*r

    disc = B*B - 4*A*C

    if disc < 0:
        return []

    sqrt_disc = math.sqrt(disc)

    t1 = (-B - sqrt_disc) / (2*A)
    t2 = (-B + sqrt_disc) / (2*A)

    points = []

    for t in [t1, t2]:

        if segment and not (0 <= t <= 1):
            continue

        x = x1 + t*dx
        z = z1 + t*dz

        points.append(gp_Pnt(x, E3.Y(), z))

    return points

# TODO    添加引用
def make_B4_L2_ERES(
        y0, x1, x2, z1, z2,   
        d1 = 50.0, d2 = 150.0, 
        e1 = 965.0, e2 = 500.0, e3 = 150.0,
        r1 = 800.0, r2 = 400.0,
        # 右侧趾端
        angle1 = 30.0, gap1 = 35.0, 
        tag = True,
        filename="B4_L2_ERES.igs"
        ):
    h1, h2 = 15.0, 15.0
    toe_fillet_radius = 5.0
    z_top = max(z1, z2)
    z_bot = min(z1, z2)
    edges = []
    edges_info = []

    # 1. 定义基础几何点
    if tag:
        E = gp_Pnt(x1, y0, z_top - e1)
        F = gp_Pnt(x1, y0, E.Z() - e2)
        G = gp_Pnt(x2, y0, z_top - e3)
        H = gp_Pnt(x2, y0, z_bot + gap1)
        
        T1_end = gp_Pnt(x1 + h1, y0, F.Z())
        T2_end = gp_Pnt(x2 - h2, y0, H.Z())
    else:
        E = gp_Pnt(x2, y0, z_top - e1)
        F = gp_Pnt(x2, y0, E.Z() - e2)
        G = gp_Pnt(x1, y0, z_top - e3)
        H = gp_Pnt(x1, y0, z_bot + gap1)
        
        T1_end = gp_Pnt(x2 - h1, y0, F.Z())
        T2_end = gp_Pnt(x1 + h2, y0, H.Z())

    # 2. 计算斜率 k1 (由 E 和 G 确定) 以及往下d1
    if x2 == x1: return None
    k1 = (G.Z() - E.Z()) / (x2 - x1)
    # print(k1)
    M = math.sqrt(k1**2 + 1)
    dx = x2 - x1
    dz = G.Z() - E.Z()
    L = math.sqrt(dx*dx + dz*dz)
    nx = -dz / L
    nz = dx / L
    # print(nx, nz)
    # 保证向下
    if nz > 0:
        nx = -nx
        nz = -nz

    # oldd1 = None
    # if e2 == 0:
    #     oldd1 = d1
    #     # d1 = d1 - e1
    
    
    E2 = gp_Pnt(E.X() + nx*d1, y0, E.Z() + nz*d1)
    G2 = gp_Pnt(G.X() + nx*d1, y0, G.Z() + nz*d1)

    if tag:
        E3 = gp_Pnt(E.X() + nx*(d1+r1), y0, E.Z() + nz*(d1+r1))
        G3 = gp_Pnt(G.X() + nx*(d1+r1), y0, G.Z() + nz*(d1+r1))
    else:
        E3 = gp_Pnt(E.X() + nx*(d1-r1), y0, E.Z() + nz*(d1+r1))
        G3 = gp_Pnt(G.X() + nx*(d1-r1), y0, G.Z() + nz*(d1+r1))

    #3 右侧斜线
    if tag:
        theta = math.radians(90 - angle1)
        k = math.tan(theta)
        x0 = T2_end.X()
        z0 = T2_end.Z()
        x_end = x2 - d2
        z_end = z0 + k * abs(x_end - x0)
        T2_slant_end = gp_Pnt(x_end, y0, z_end)
    else:
        theta = math.radians(90 + angle1)
        k = -math.tan(theta)
        x0 = T2_end.X()
        z0 = T2_end.Z()
        x_end = x1 + d2
        z_end = z0 + k * abs(x_end - x0)
        T2_slant_end = gp_Pnt(x_end, y0, z_end)   

    # 4 右侧圆弧
    # E2G2 直线
    k1 = (G2.Z() - E2.Z()) / (G2.X() - E2.X())
    # print(k1)
    b = E2.Z() - k1 * E2.X()
    # 圆心 x
    if tag:
        x_c = x_end - r2
    else:
        x_c = x_end + r2
    # 直线偏移量
    offset = r2 * math.sqrt(k1**2 + 1)
    # 选择正确方向（通常是减）
    z_c = k1 * x_c + b - offset
    C = gp_Pnt(x_c, y0, z_c)
    # print('C')
    # print(C.X(), C.Y(), C.Z())
    T_v = gp_Pnt(x_end, y0, z_c)
    a = k1
    b_line = -1
    c = b
    x0 = C.X()
    z0 = C.Z()

    den = a*a + b_line*b_line

    x_t = (b_line*(b_line*x0 - a*z0) - a*c) / den
    z_t = (a*(-b_line*x0 + a*z0) - b_line*c) / den

    T_s = gp_Pnt(x_t, y0, z_t)


    edges.append(BRepBuilderAPI_MakeEdge(F, T1_end).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(E, G).Edge())
    # edges.append(BRepBuilderAPI_MakeEdge(E2, T_s).Edge())

    edges.append(BRepBuilderAPI_MakeEdge(E3, G3).Edge())
    axis = gp_Ax2(T1_end, gp_Dir(0,1,0))
    circle = gp_Circ(axis, r1)
    edge_circle = BRepBuilderAPI_MakeEdge(circle).Edge()
    edges.append(edge_circle)
    nx2 = dz
    nz2 = -dx
    dist = abs(nx2*(T1_end.X()-E3.X()) + nz2*(T1_end.Z()-E3.Z())) / math.sqrt(nx2*nx2 + nz2*nz2)
    # print("distance =", dist)
    # print("r1 =", r1)

    circle = gp_Circ(gp_Ax2(C, gp_Dir(0,1,0)), r2)
    if tag:
        arc = GC_MakeArcOfCircle(circle, T_s, T_v, True).Value()
    else:
        arc = GC_MakeArcOfCircle(circle, T_v, T_s, True).Value()
    edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
    edges.append(edge_arc)


    edges.append(BRepBuilderAPI_MakeEdge(T_v, T2_slant_end).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(T2_slant_end, T2_end).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(T2_end, H).Edge())

    if tag:
        edges.append(BRepBuilderAPI_MakeEdge(H, gp_Pnt(x2, y0, z_top)).Edge())
        edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(x2, y0, z_top), gp_Pnt(x1, y0, z_top)).Edge())
        edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(x1, y0, z_top), F).Edge())
    else:
        edges.append(BRepBuilderAPI_MakeEdge(H, gp_Pnt(x1, y0, z_top)).Edge())
        edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(x1, y0, z_top), gp_Pnt(x2, y0, z_top)).Edge())
        edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(x2, y0, z_top), F).Edge())

    
    # export_edges_to_iges(edges, "aaa.igs")
    # # 左侧圆弧
    # # 假设 E2, G2, T1_end 已经定义好了
    pts = line_circle_intersection(E3, G3, T1_end, r1, segment=False)

    # print("交点数量:", len(pts))

    left_circle_center = None
    for p in pts:
        if (p.X() >= T1_end.X() and tag) or (p.X() <= T1_end.X() and not tag):
            left_circle_center = p
            break
    # print('left_circle_center')
    # print(left_circle_center.X(), left_circle_center.Y(), left_circle_center.Z())
    # aaaaaaaaaaaaaaaaaaaaaaaaa

    new_E2, t = project_point_to_line(E2, G2, left_circle_center)
    left_fillet_center, left_toe_tangent, left_arc_tangent, left_trim = make_line_circle_fillet_xz(
        T1_end, F, left_circle_center, new_E2, toe_fillet_radius
    )
    # print('new_E2')
    # print(new_E2.X(), new_E2.Y(), new_E2.Z())
    # print('T_s')
    # print(T_s.X(), T_s.Y(), T_s.Z())

    edges.append(BRepBuilderAPI_MakeEdge(new_E2, T_s).Edge())


    axis = gp_Ax2(left_circle_center, gp_Dir(0,1,0))  # 以Y轴为法向（XZ平面圆弧）
    circle1 = gp_Circ(axis, r1)
    # 圆弧从切点 C 到 T1_end
    edges.append(BRepBuilderAPI_MakeEdge(circle1, new_E2, T1_end).Edge())


    # export_edges_to_iges(edges, "aaa.igs")

    wire_maker = BRepBuilderAPI_MakeWire()

    if tag:
        left_toe_edge = BRepBuilderAPI_MakeEdge(F, left_toe_tangent).Edge()
        wire_maker.Add(left_toe_edge)
        info = extract_edge_info(left_toe_edge)
        info['ref'] = {
                            'start':{
                                'type': 'Z',
                                'value': z_top,
                                'parameter': e1 + e2
                            },
                            'end':{
                                'type': 'X',
                                'value': x1,
                                'parameter': h1 - left_trim
                            }
                        }
        edges_info.append(info)

        left_fillet_edge, left_fillet_r = make_minor_arc_xz(
            left_fillet_center, left_toe_tangent, left_arc_tangent
        )
        wire_maker.Add(left_fillet_edge)
        info = extract_edge_info(left_fillet_edge)
        info['ref'] = {
                        'parameter': left_fillet_r
                        }
        edges_info.append(info)

        axis = gp_Ax2(left_circle_center, gp_Dir(0,1,0))
        circle1 = gp_Circ(axis, r1)
        arc_edge = BRepBuilderAPI_MakeEdge(circle1, left_arc_tangent, new_E2).Edge()
        wire_maker.Add(arc_edge)
        info = extract_edge_info(arc_edge)
        info['ref'] = {
                        'parameter': r1
                        }
        edges_info.append(info)


        wire_maker.Add(BRepBuilderAPI_MakeEdge(new_E2, T_s).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(new_E2, T_s).Edge()
        info = extract_edge_info(tmp_edge)
        if e1 != e3:
            info['ref'] = {
                            'line':{
                                'type': 'stiffener',
                                'parameter': d1
                            }
                        }
        else:
            info['ref'] = {
                            'line':{
                                'type': 'Z',
                                'value': z_top,
                                'parameter': d1

                            }
                        }
        edges_info.append(info)



        circle = gp_Circ(gp_Ax2(C, gp_Dir(0,1,0)), r2)
        arc = GC_MakeArcOfCircle(circle, T_s, T_v, True).Value()
        edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
        wire_maker.Add(edge_arc)
        tmp_edge = edge_arc
        info = extract_edge_info(tmp_edge)
        info['ref'] = {
                        'parameter': r2
                        }
        edges_info.append(info)



        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_v, T2_slant_end).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(T_v, T2_slant_end).Edge()
        info = extract_edge_info(tmp_edge)
        info['ref'] = {

                        'line':{
                            'type': 'X',
                            'value': x2,
                            'parameter': d2
                        }
                    }
        edges_info.append(info)


        wire_maker.Add(BRepBuilderAPI_MakeEdge(T2_slant_end, T2_end).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(T2_slant_end, T2_end).Edge()
        info = extract_edge_info(tmp_edge)
        info['ref'] = {
                        'line':{
                            'type': 'X',
                            'value': x2,
                            'parameter': str(angle1) + 'deg'
                        }
                    }
        edges_info.append(info)




        wire_maker.Add(BRepBuilderAPI_MakeEdge(T2_end, H).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(T2_end, H).Edge()
        info = extract_edge_info(tmp_edge)
        info['ref'] = {
                        'start':{
                            'type': 'X',
                            'value': x2,
                            'parameter': h2
                        },
                        'end':{
                            'type': 'Z',
                            'value': z_bot,
                            'parameter': gap1
                        }
                    }
        edges_info.append(info)
        # 边界
        wire_maker.Add(BRepBuilderAPI_MakeEdge(H, gp_Pnt(x2, y0, z_top)).Edge())
        wire_maker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(x2, y0, z_top), gp_Pnt(x1, y0, z_top)).Edge())
        wire_maker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(x1, y0, z_top), F).Edge())
        wire = wire_maker.Wire()
    else:
        wire_maker.Add(BRepBuilderAPI_MakeEdge(H, T2_end).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(H, T2_end).Edge()
        info = extract_edge_info(tmp_edge)
        info['ref'] = {
                        'end':{
                            'type': 'X',
                            'value': x1,
                            'parameter': h2
                        },
                        'start':{
                            'type': 'Z',
                            'value': z_bot,
                            'parameter': gap1
                        }
                    }
        edges_info.append(info)
  
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T2_end, T2_slant_end).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(T2_end, T2_slant_end).Edge()
        info = extract_edge_info(tmp_edge)
        info['ref'] = {
                        'line':{
                            'type': 'X',
                            'value': x1,
                            'parameter': str(angle1) + 'deg'
                        }
                    }
        edges_info.append(info)      
        
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T2_slant_end, T_v).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(T2_slant_end, T_v).Edge()
        info = extract_edge_info(tmp_edge)
        info['ref'] = {

                        'line':{
                            'type': 'X',
                            'value': x1,
                            'parameter': d2
                        }
                    }
        edges_info.append(info)


        circle = gp_Circ(gp_Ax2(C, gp_Dir(0,1,0)), r2)
        arc = GC_MakeArcOfCircle(circle, T_v, T_s, True).Value()
        edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
        wire_maker.Add(edge_arc)
        tmp_edge = edge_arc
        info = extract_edge_info(tmp_edge)
        info['ref'] = {
                        'parameter': r2
                        }
        edges_info.append(info)

        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_s, new_E2).Edge())
        tmp_edge = BRepBuilderAPI_MakeEdge(T_s, new_E2).Edge()
        info = extract_edge_info(tmp_edge)
        if e1 != e3:
            info['ref'] = {
                            'line':{
                                'type': 'stiffener',
                                'parameter': d1
                            }
                        }
        else:
            info['ref'] = {
                            'line':{
                                'type': 'Z',
                                'value': z_top,
                                'parameter': d1 + e1
                            }
                        }
        edges_info.append(info)

        axis = gp_Ax2(left_circle_center, gp_Dir(0,1,0))
        circle1 = gp_Circ(axis, r1)
        arc_edge = BRepBuilderAPI_MakeEdge(circle1, new_E2, left_arc_tangent).Edge()
        wire_maker.Add(arc_edge)
        info = extract_edge_info(arc_edge)
        info['ref'] = {
                        'parameter': r1
                        }
        edges_info.append(info)

        left_fillet_edge, left_fillet_r = make_minor_arc_xz(
            left_fillet_center, left_arc_tangent, left_toe_tangent
        )
        wire_maker.Add(left_fillet_edge)
        info = extract_edge_info(left_fillet_edge)
        info['ref'] = {
                        'parameter': left_fillet_r
                        }
        edges_info.append(info)

        left_toe_edge = BRepBuilderAPI_MakeEdge(left_toe_tangent, F).Edge()
        wire_maker.Add(left_toe_edge)
        info = extract_edge_info(left_toe_edge)
        info['ref'] = {
                            'end':{
                                'type': 'Z',
                                'value': z_top,
                                'parameter': e1 + e2
                            },
                            'start':{
                                'type': 'X',
                                'value': x2,
                                'parameter': h1 - left_trim
                            }
                        }
        edges_info.append(info)
        # Boundary
        wire_maker.Add(BRepBuilderAPI_MakeEdge(F, gp_Pnt(x2, y0, z_top)).Edge())
        wire_maker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(x2, y0, z_top), gp_Pnt(x1, y0, z_top)).Edge())
        wire_maker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(x1, y0, z_top), H).Edge())
        wire = wire_maker.Wire()




    # ===== 导出 IGES =====
    if wire_maker.IsDone():
        final_face = BRepBuilderAPI_MakeFace(wire_maker.Wire()).Face()
        writer = IGESControl_Writer()
        Interface_Static.SetCVal("write.iges.unit", "MM")
        writer.AddShape(final_face)
        writer.Write(filename)
        # print(f"✅ 已成功生成 Face 并导出：{filename}")
        return final_face, edges_info
    return None

    


if __name__ == "__main__":
    # 使用测试参数调用
  

    make_B4_L2_ERES(
        10290.0, 307650, 310906, 10985.0, 8090.0,
        d1=50.0, d2=150.0, 
        e1=1930.0, e2=500, e3=1930.0,
        angle1=30.0, gap1=35.0,
        # tag=False,
        filename="B4_L2_ERES.igs"
    )
