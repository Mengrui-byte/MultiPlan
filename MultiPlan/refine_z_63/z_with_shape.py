import json
from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace,
)
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.IGESControl import IGESControl_Writer, IGESControl_Reader
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.Geom import Geom_Plane
from OCC.Core.GeomAPI import GeomAPI_IntCS, GeomAPI_ProjectPointOnCurve
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

# ========= 参数 =========
x0 = 175865

# x_start = 169200
# x_end = 219400
'''json_path = "dk2_sections.json"
shape_iges_path = "shape.igs"'''
TOL = 1e-6
# ========================


def almost_equal(a, b, tol=TOL):
    return abs(a - b) < tol


def safe_edge(p1, p2):
    if p1.Distance(p2) < TOL:
        return None
    mk = BRepBuilderAPI_MakeEdge(p1, p2)
    return mk.Edge() if mk.IsDone() else None


# ================= 台阶底边生成逻辑 =================

def add_x_line(edges, x1, x2, y, z):
    if almost_equal(x1, x2): return
    e = safe_edge(gp_Pnt(x1, y, z), gp_Pnt(x2, y, z))
    if e: edges.append(e)


def add_y_line(edges, x, y1, y2, z):
    if almost_equal(y1, y2): return
    e = safe_edge(gp_Pnt(x, y1, z), gp_Pnt(x, y2, z))
    if e: edges.append(e)


def build_x_chain(groups, x_start, x_end):
    chain = [x_start]
    for g in groups:
        x_min, x_max = g["yz_x"]
        if x_max < x0:
            chain.append(x_max)
        elif x_min > x0:
            chain.append(x_min)
    chain.append(x_end)
    return chain


def get_section_at_z(group, z):
    return next((s for s in group["sections"] if s["z"] == z), None)


def has_double_y(sec):
    # return sec and "y1" in sec and "y2" in sec
    if sec:
        if sec["y1"]!=None and sec["y2"]!=None:
            return True
        else:
            return False
    else:
        return False


def process_z_section(z, groups, edges, result_value, bottom_list, top_list, y0, pt_2, pt_3, start, end):
    print(f"----------------------------z={z}-----------------------------------")
    x_chain = build_x_chain(groups, start, end)

    current_y = None
    x_is_end = False
    y_is_end = False
    for i, group in enumerate(groups):
        x_min, x_max = group["yz_x"]
        sec = get_section_at_z(group, z)
        if not sec: continue

        has_y1 = sec["y1"]!=None
        has_y2 = sec["y2"]!=None
        left_side = x_max < x0
        x_split = x_max if left_side else x_min

        if has_y1 and has_y2:
            y1, y2 = sec["y1"], sec["y2"]
            print(f"[Group {i}] 双Y  x={x_split}  y1={y1} → y2={y2}")

            if current_y is None:
                add_x_line(edges, x_chain[i], x_split, y1, z)
            else:
                add_x_line(edges, x_chain[i], x_split, current_y, z)

            add_y_line(edges, x_split, y1, y2, z)
            current_y = y2

        elif has_y1 or has_y2:
            if has_y1:
                y = sec["y1"]
            else:
                y= sec["y2"]
            prev_sec = get_section_at_z(groups[i - 1], z) if i > 0 else None
            next_sec = get_section_at_z(groups[i + 1], z) if i < len(groups) - 1 else None

            prev_double = has_double_y(prev_sec)
            next_double = has_double_y(next_sec)

            # 单Y靠左
            if prev_double:
                print(f"[Group {i}] 单Y(靠左) x={x_split} y1={y}")

                if current_y is None:  # 不可能存在的情况
                    add_x_line(edges, x_chain[i], x_split, y, z)
                    current_y = y
                else:     # 存在不确定的规律
                    add_x_line(edges, x_chain[i], x_split, current_y, z)
                    current_y = y
                if x_split < x0:
                    add_y_line(edges, x_split, y, y0, z)
                    y_is_end = True
                    if z==pt_2 or z==pt_3: # 这里是二、四平台高度需要确定规则后根据方案自主解析传入
                        add_x_line(edges, x_split, end, y0, z)
                    elif z < pt_2: #
                        for x_bottom in bottom_list:
                                if x_bottom>x_split:
                                    x = x_bottom
                                    break
                        add_x_line(edges, x_split, x, y0, z)
                    else:
                        for x_top in top_list:
                                if x_top>x_split:
                                    x = x_top
                                    break
                        add_x_line(edges, x_split, x, y0, z)
                    current_y = y0
                else:
                    add_y_line(edges, x_split, y, 0, z)
                    current_y = 0
                    print(f"Z={z} 最终右延伸 X线: y={current_y} → x_end")
                    add_x_line(edges, x_split, x_chain[-1], current_y, z)
                    x_is_end = True

            # 单Y靠右
            elif next_double:
                print(f"[Group {i}] 单Y(靠右) x={x_split} y1={y}")
                if z==pt_2 or z==pt_3:
                    add_x_line(edges, start, x_split, y0, z)
                elif z<pt_2:
                    for index, x_bottom in enumerate(bottom_list):
                        if x_bottom>x_split:
                            if x_split == bottom_list[index-1]:
                                x = bottom_list[index-2]
                            else:
                                x = bottom_list[index-1]
                            break
                    add_x_line(edges, x, x_split, y0, z)
                    if x not in bottom_list:
                        print("!!!!!!!!!!!!!!!!!!!!!!!!!!!")
                else:
                    for index, x_top in enumerate(top_list):
                        if x_top>x_split:
                            if x_split == top_list[index-1]:
                                x = top_list[index-2]
                            else:
                                x = top_list[index-1]
                            break
                    add_x_line(edges, x, x_split, y0, z)
                add_y_line(edges, x_split, y0, y, z)
                y_is_end = False
                add_x_line(edges, x_split, x_chain[i + 1], y, z)
                current_y = y

            # 单Y孤立（∩形）
            else: # 带特判
                print(f"[Group {i}] 单Y(孤立∩形) x={x_split} y1={y}")
                if x_split < x0:
                    add_x_line(edges, start, x_split, y, z)
                    add_y_line(edges, x_split, y, y0, z)
                    y_is_end = True
                    if z == pt_2 or z == pt_3:
                        add_x_line(edges, x_split, end, y0, z)
                    elif z < pt_2: #这里抄make_z_template_copy2.py的代码逻辑改一下
                        for x_bottom in bottom_list:
                                if x_bottom>x_split:
                                    x = x_bottom
                                    break
                        add_x_line(edges, x_split, x, y0, z)
                    else:
                        for x_top in top_list:
                                if x_top>x_split:
                                    x = x_top
                                    break
                        add_x_line(edges, x_split, x, y0, z)
                    current_y = y0
                else:
                    if z == pt_2 or z == pt_3:
                        add_x_line(edges, start, x_split, y0, z)
                    elif z<pt_2:
                        for index, x_bottom in enumerate(bottom_list):
                            if x_bottom>x_split:
                                if x_split == bottom_list[index-1]:
                                    x = bottom_list[index-2]
                                else:
                                    x = bottom_list[index-1]
                                break
                        add_x_line(edges, x, x_split, y0, z)
                    else:
                        for index, x_top in enumerate(top_list):
                            if x_top>x_split:
                                if x_split == top_list[index-1]:
                                    x = top_list[index-2]
                                else:
                                    x = top_list[index-1]
                                break
                        # x = top_list[-1]
                        add_x_line(edges, x, x_split, y0, z)
                    add_y_line(edges, x_split, y0, y, z)
                    add_x_line(edges, x_split, end, y, z)
                    current_y = y
                    x_is_end = True
    # z_values = [
    #     section["z"]
    #     for section in groups[-1].get("sections", [])
    #     if "z" in section
    # ]
    # z_values.sort()
    if current_y is not None and x_is_end == False and y_is_end == False:
    # if current_y is not None and x_is_end == False:
        add_x_line(edges, x_chain[-2], x_chain[-1], current_y, z)
    


# ================= 壳体截面 =================

def read_shape(path):
    reader = IGESControl_Reader()
    reader.ReadFile(path)
    reader.TransferRoots()
    return reader.OneShape()


def make_z_plane(z):
    return gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1))


def section_at_z(shape, z):
    section = BRepAlgoAPI_Section(shape, make_z_plane(z), False)
    section.ComputePCurveOn1(True)
    section.Approximation(True)
    section.Build()
    if not section.IsDone():
        return []

    edges = []
    exp = TopExp_Explorer(section.Shape(), TopAbs_EDGE)
    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()
    return edges


def edge_midpoint(e):
    c = BRepAdaptor_Curve(e)
    return c.Value((c.FirstParameter() + c.LastParameter()) * 0.5)


def get_endpoints(edges):
    pts = []
    for e in edges:
        curve, u1, u2 = BRep_Tool.Curve(e)
        pts.append(curve.Value(u1))
        pts.append(curve.Value(u2))
    return pts


# ================= 底边分链 =================

def edges_at_z(edges, z):
    return [e for e in edges if abs(edge_midpoint(e).Z() - z) < TOL]


def sort_edges_into_chains(edges):
    chains, unused = [], edges[:]
    while unused:
        chain = [unused.pop()]
        extended = True
        while extended:
            extended = False
            end_pts = get_endpoints(chain)
            for e in unused[:]:
                pts = get_endpoints([e])
                if any(p.Distance(q) < TOL for p in pts for q in end_pts):
                    chain.append(e)
                    unused.remove(e)
                    extended = True
        chains.append(chain)
    return chains


def sort_chain_by_x(chain):
    return sorted(chain, key=lambda e: edge_midpoint(e).X())


# ================= ⭐ 精确裁剪壳体截线 =================

def inside_halfspaces(p, x_min, x_max):
    return (x_min - TOL <= p.X() <= x_max + TOL) and (p.Y() >= -TOL)


def unique_sorted_params(params):
    params = sorted(params)
    out = []
    for u in params:
        if not out or abs(u - out[-1]) > TOL:
            out.append(u)
    return out


def intersect_curve_with_plane_params(curve, u1, u2, plane_gp):
    geom_plane = Geom_Plane(plane_gp)
    inter = GeomAPI_IntCS(curve, geom_plane)
    params = []
    if not inter.IsDone():
        return params

    for i in range(1, inter.NbPoints() + 1):
        p = inter.Point(i)

        proj = GeomAPI_ProjectPointOnCurve(p, curve)
        if proj.NbPoints() == 0:
            continue
        u = proj.LowerDistanceParameter()
        if u1 - TOL <= u <= u2 + TOL:
            # clamp 到区间内，减少后续 build edge 的异常
            if u < u1:
                u = u1
            elif u > u2:
                u = u2
            params.append(u)
    return params


def split_edge_by_planes(edge, x_min, x_max):
    curve, u1, u2 = BRep_Tool.Curve(edge)
    if curve is None:
        return []

    plane_xmin = gp_Pln(gp_Pnt(x_min, 0, 0), gp_Dir(1, 0, 0))
    plane_xmax = gp_Pln(gp_Pnt(x_max, 0, 0), gp_Dir(1, 0, 0))
    plane_y0 = gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0))

    params = [u1, u2]
    params += intersect_curve_with_plane_params(curve, u1, u2, plane_xmin)
    params += intersect_curve_with_plane_params(curve, u1, u2, plane_xmax)
    params += intersect_curve_with_plane_params(curve, u1, u2, plane_y0)

    params = unique_sorted_params(params)

    sub_edges = []
    for a, b in zip(params[:-1], params[1:]):
        if b - a <= TOL:
            continue
        mk = BRepBuilderAPI_MakeEdge(curve, a, b)
        if mk.IsDone():
            sub_edges.append(mk.Edge())
    return sub_edges


def clip_section_edges_precise(section_edges, x_min, x_max):
    clipped = []
    for e in section_edges:
        for se in split_edge_by_planes(e, x_min, x_max):
            if inside_halfspaces(edge_midpoint(se), x_min, x_max):
                clipped.append(se)
    return clipped


# ================= 构面 =================

def build_wire_edges_from_chain(chain, section_edges, z, builder, compound):
    chain = sort_chain_by_x(chain)
    pts = get_endpoints(chain)
    bot_left = min(pts, key=lambda p: p.X())
    bot_right = max(pts, key=lambda p: p.X())

    top_edges = clip_section_edges_precise(section_edges, bot_left.X(), bot_right.X())
    if not top_edges:
        print(f"Z={z} 顶部曲线缺失")
        return

    top_pts = get_endpoints(top_edges)
    top_left = min(top_pts, key=lambda p: p.X())
    top_right = max(top_pts, key=lambda p: p.X())

    left_wall = safe_edge(top_left, bot_left)
    right_wall = safe_edge(top_right, bot_right)

    edge_count = 0

    for e in top_edges:
        builder.Add(compound, e)
        edge_count += 1

    if right_wall:
        builder.Add(compound, right_wall)
        edge_count += 1
    
    for e in reversed(chain):
        builder.Add(compound, e)
        edge_count += 1

    if left_wall:
        builder.Add(compound, left_wall)
        edge_count += 1


def make_faces_at_z(z, shape, bottom_edges, builder, compound):
    section_edges = section_at_z(shape, z)
    bottom_z = edges_at_z(bottom_edges, z)
    chains = sort_edges_into_chains(bottom_z)
    print(f"Z={z} 底边链数: {len(chains)}")

    for chain in chains:
        build_wire_edges_from_chain(chain, section_edges, z, builder, compound)


# ================= 主程序 =================

def make_z_shape(json_path, shape_iges_path, output_path, bottom_list, top_list, y_max, pt_2, pt_3,start,end):
    with open(json_path, "r", encoding="utf-8") as f:
        groups = json.load(f)

    groups.sort(key=lambda g: g["yz_x"][0])
    first_z = [sec['z'] for sec in groups[0]['sections']]
    last_z = [sec['z'] for sec in groups[-1]['sections']]
    max_first = max(first_z)
    max_last = max(last_z)
    if max_first < max_last:
        result_value = max_first
    elif max_last < max_first:
        result_value = max_last
    else:
        result_value = max_first
    bottom_edges = []
    all_z = sorted({sec["z"] for g in groups for sec in g["sections"]})
    writer = IGESControl_Writer()
    builder = BRep_Builder()
    compound_1 = TopoDS_Compound()
    builder.MakeCompound(compound_1)
    
    if pt_2 not in all_z:
        has_pt2 = False
    else:
        has_pt2 = True
    if pt_3 not in all_z:
        has_pt3 = False
    else:
        has_pt3 = True
    for z in all_z:
        process_z_section(z, groups, bottom_edges, result_value, bottom_list, top_list, y_max, pt_2, pt_3, start, end)
    
    if has_pt2 == False:
        has_pt2 = True
        add_x_line(bottom_edges, start, end, y_max, pt_2)

    if has_pt3 == False:
        has_pt3 = True
        add_x_line(bottom_edges, start, end, y_max, pt_3)
    import os
    for e in bottom_edges:
        builder.Add(compound_1, e)
    writer.AddShape(compound_1)
    writer.Write(os.path.join("data","1_z_section_faces_test.igs"))

    shape = read_shape(shape_iges_path)

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    if pt_2 not in all_z:
        all_z.append(pt_2)
    if pt_3 not in all_z:
        all_z.append(pt_3)
    all_z.sort()
    for z in all_z:
        make_faces_at_z(z, shape, bottom_edges, builder, compound)

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    for e in bottom_edges:
        builder.Add(compound, e)
    writer.AddShape(compound)
    writer.Write(output_path)

    print("\n🎉 所有Z截面封闭面已生成 → z_section_faces.igs")


if __name__ == "__main__":

    with open("FR_info.json", 'r', encoding='utf-8') as f:
        bottom_fr = json.load(f)
    print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    with open("FR_info_top.json", 'r', encoding='utf-8') as f:
        top_fr = json.load(f)
    print(f"📌 Loaded {len(top_fr)} top_fr")

    bottom_list = []
    top_list = []
    for fr in bottom_fr:
        bottom_list.append(fr.get("X_sum"))
    for fr in top_fr:
        top_list.append(fr.get("X_sum"))
    bottom_list.sort()
    top_list.sort()
    make_z_shape("dk2_sections_test.json","shape.igs","1_z_section_faces_test.igs",bottom_list,top_list)
