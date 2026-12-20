#补板开孔
from collections import defaultdict
import json
import os
from pathlib import Path
import random
import uuid
from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir, gp_Elips, gp_Circ, gp_Ax2
from OCC.Core.GC import GC_MakeArcOfCircle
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
from OCC.Core.gp import gp_Pln, gp_Dir, gp_Pnt, gp_Ax1, gp_Ax2, gp_Trsf
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section, BRepAlgoAPI_Cut, BRepAlgoAPI_Common, BRepAlgoAPI_Fuse
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeHalfSpace
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCC.Core.TopoDS import TopoDS_Shape
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GCPnts import GCPnts_UniformAbscissa
from OCC.Core.Geom import Geom_Line
from OCC.Core.IntCurvesFace import IntCurvesFace_ShapeIntersector
from multiplan.cargo.geometry.yz_plane_overlap import find_overlapping_yz_plane_x_values



import numpy as np

import sys





from multiplan.cargo.y_planes.rib_split import split_y_face_by_ribs

from multiplan.cargo.geometry.hull_scan import find_edge_x_by_igs
from multiplan.cargo.y_planes.plane_faces import make_y_plane_faces_from_igs, add_z_lines_to_y_plane_result, add_capsule_holes_to_y_plane_result

from multiplan.cargo.geometry.iges_z_values import get_z_values_from_igs


# sys.path.append('refine_x62')
from multiplan.cargo.geometry.ocx_section import SectionParams, extract_section_curves

import xml.etree.ElementTree as ET


# ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————
from multiplan.cargo.y_planes.templates.b3_l1_fillet import make_B3_L1_ERES, make_B3_L1_ERER_new

from multiplan.cargo.y_planes.templates.b4_l2_fillet import make_B4_L2_ERES

# ————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————


from multiplan.cargo.y_planes.templates.b4_l3 import make_B4_L3_ERES, make_B4_L3_ERER, make_B4_L3_ESES
from multiplan.cargo.y_planes.templates.b5_l2 import make_B5_L2_EREK1, make_B5_L4_ESES 


from multiplan.cargo.y_planes.z_sections import process_z_section, get_endpoints
from multiplan.cargo.geometry.iges_z_query import make_igs_z_query
try:
    from multiplan.cargo.y_planes.longitudinal_rules import export_longitudinal_y_rules
except ImportError:
    from multiplan.cargo.y_planes.longitudinal_rules import export_longitudinal_y_rules

# from ocx_id_utils import assert_unique_nplcid_ids, reserve_start_id



# TODO 识别目前ocx里的最大ID
START_ID_BASE = 10000
start_id = START_ID_BASE
ref_dict = {}

# 手动调试 Y 结构的 X 生成范围。
# Y_TEST_X_MIN = 148500
# Y_TEST_X_MAX = 206700

OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}


def _expand_ocx_qnames(root):
    for element in root.iter():
        if (
            isinstance(element.tag, str)
            and not element.tag.startswith("{")
            and ":" in element.tag
        ):
            prefix, local_name = element.tag.split(":", 1)
            if prefix in {"ocx", "ns0"}:
                element.tag = "{%s}%s" % (OCX_NS, local_name)
        for name, value in list(element.attrib.items()):
            if isinstance(name, str) and not name.startswith("{") and ":" in name:
                prefix, local_name = name.split(":", 1)
                if prefix in {"ocx", "ns0"}:
                    del element.attrib[name]
                    element.set("{%s}%s" % (OCX_NS, local_name), value)

def get_max_y(json_path):
    # data_root = 'data/stepinfo'
    # step_json = os.path.join(data_root, 'steps_result.json')


    with open(json_path, 'r', encoding='utf-8') as f:
        step_results = json.load(f)

    max_y = float('-inf')

    for id, compartment in step_results.items():
        steps = compartment['steps']

        for step in steps:
            if step['Y2'] > max_y:
                max_y = step['Y2']

    return max_y


# 处理线型igs
def read_iges_shape(path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError(f"IGES read failed, status={status}")
    reader.TransferRoots()
    return reader.OneShape()

def build_mirror_tsrf():
    trsf = gp_Trsf()
    plane = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0))
    trsf.SetMirror(plane)
    return trsf

def has_y_negative(edge):
    curve = BRepAdaptor_Curve(edge)
    sampler = GCPnts_UniformAbscissa(curve, 10)

    for i in range(1, sampler.NbPoints() + 1):
        p = curve.Value(sampler.Parameter(i))
        if p.Y() < 0:
            return True
    return False
                    

def section_shape_by_z(shape, z):
    plane = gp_Pln(gp_Pnt(0,0,z), gp_Dir(0,0,1))
    section = BRepAlgoAPI_Section(shape, plane, False)
    section.ComputePCurveOn1(True)
    section.Approximation(False)
    section.Build()
    if not section.IsDone():
        raise RuntimeError("BRepAlgoAPI_Section failed.")
    # return section.Shape()
    section_shape = section.Shape()
    explorer = TopExp_Explorer(section_shape, TopAbs_EDGE)
    mirror_tsrf = build_mirror_tsrf()

    edges_pos = []
    edges_mirrored = []

    while explorer.More():
        edge = topods.Edge(explorer.Current())

        if has_y_negative(edge):
            transformer = BRepBuilderAPI_Transform(edge, mirror_tsrf)
            new_edge = topods.Edge(transformer.Shape())
            edges_mirrored.append(new_edge)

        explorer.Next()



    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    for e in edges_mirrored:
        builder.Add(compound, e)

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(compound)

    igs_path = os.path.join('z_dir', f"z_{z}.igs")
    writer.Write(igs_path)



    return edges_mirrored


def build_y_plane(y0):
    return gp_Pln(gp_Pnt(0, y0, 0), gp_Dir(0, 1, 0))

# def edge_to_curve(edge):
#     curve_handle, first, last = BRep_Tool.Curve(edge)
#     return curve_handle, first, last

def intersert_edge_with_plane(edge, plane):
    face = BRepBuilderAPI_MakeFace(plane, -1e6, 1e6, -1e6, 1e6).Face()

    intersector = IntCurvesFace_ShapeIntersector()
    intersector.Load(face, 1e-6)

    curve = BRepAdaptor_Curve(edge)
    first = curve.FirstParameter()
    last = curve.LastParameter()
    # print(first, last)

    intersector.Perform(curve, first, last)
    

    pts = []

    for i in range(1, intersector.NbPnt() + 1):
        p = intersector.Pnt(i)
        pts.append((p.X(), p.Y(), p.Z()))

    return pts

def find_intersections(edges_mirrored, y0):
    plane = build_y_plane(y0)

    all_pts = []

    for edge in edges_mirrored:
        pts = intersert_edge_with_plane(edge, plane)
        if pts != None:
            all_pts.extend(pts)

    return all_pts

# ——————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————————
# 所有内部线按照z分类
def split_edges_by_z(edges, z_tol=1e-3, z_round=3):
    z_groups = defaultdict(list)

    for edge in edges:
        [p1, p2] = get_endpoints([edge])
        z1, z2 = p1.Z(), p2.Z()

        if abs(z1 - z2) > z_tol:
            continue

        z = round((z1 + z2) / 2, z_round)
        z_groups[z].append(edge)

    return dict(z_groups)

# --------------------------------------------------------------------------------------------------------
def edge_y_intervals(edge):
    curve, u1, u2 = BRep_Tool.Curve(edge)
    p1 = curve.Value(u1)
    p2 = curve.Value(u2)

    return min(p1.Y(), p2.Y()), max(p1.Y(), p2.Y()), p1, p2

def merge_x_lines(edges, tol = 1e3):
    intervals = []

    for e in edges:
        y0, y1, _, _ = edge_y_intervals(e)
        intervals.append((y0, y1))

    if not intervals:
        return []
    
    intervals.sort(key = lambda x:x[0])
    merged = []

    cur_y0 , cur_y1 = intervals[0]

    for y0, y1 in intervals[1:]:
        if y0 <= cur_y1 + tol:
            cur_y1 = max(cur_y1, y1)
        else:
            merged.append((cur_y0, cur_y1))
            cur_y0, cur_y1 = y0, y1

    merged.append((cur_y0, cur_y1))
    return merged

def sort_x_intervals(x_intervals):
    items = []

    for x, intervals in x_intervals.items():
        for interval in intervals:
            items.append({
                "interval": interval,
                "x": x
            })

    items.sort(key=lambda item: item["x"])

    return items

# 每个z平台找到所有x线 并 拼接
def find_x_edge(edges, x_tol=1e-3, x_round=3):
    
    subedges = defaultdict(list)
    x_intervals = defaultdict(list)
    for edge in edges:
        [p1, p2] = get_endpoints([edge])
        x1, x2= p1.X(), p2.X()

        if abs(x1 - x2) > x_tol:
            continue

        x = round((x1 + x2) / 2, x_round)
        subedges[x].append(edge)
    

    for x in subedges:
        # print(x)
        x_edges = subedges[x]
        merge_intervals = merge_x_lines(x_edges)

        x_intervals[x] = merge_intervals

    x_intervals_final = sort_x_intervals(x_intervals)



    return x_intervals_final

# --------------------------------------------------------------------------------------------------------

def edge_x_intervals(edge):
    curve, u1, u2 = BRep_Tool.Curve(edge)
    p1 = curve.Value(u1)
    p2 = curve.Value(u2)

    return min(p1.X(), p2.X()), max(p1.X(), p2.X()), p1, p2

def merge_y_lines(edges, tol = 1e3):
    intervals = []

    for e in edges:
        x0, x1, _, _ = edge_x_intervals(e)
        intervals.append((x0, x1))

    if not intervals:
        return []
    
    intervals.sort(key = lambda x:x[0])
    merged = []

    cur_x0 , cur_x1 = intervals[0]

    for x0, x1 in intervals[1:]:
        if x0 <= cur_x1 + tol:
            cur_x1 = max(cur_x1, x1)
        else:
            merged.append((cur_x0, cur_x1))
            cur_x0, cur_x1 = x0, x1

    merged.append((cur_x0, cur_x1))
    return merged

def sort_y_intervals(y_intervals):
    items = []

    for y, intervals in y_intervals.items():
        for interval in intervals:
            items.append({
                "interval": interval,
                "y": y
            })

    items.sort(key=lambda item: item["interval"][0])

    return items

# 每个z平台找到所有y线 并 拼接 （y线就是y不变的线
def find_y_edge(edges, y_tol=1e-3, y_round=3):
    
    subedges = defaultdict(list)
    y_intervals = defaultdict(list)
    for edge in edges:
        [p1, p2] = get_endpoints([edge])
        y1, y2= p1.Y(), p2.Y()

        if abs(y1 - y2) > y_tol:
            continue

        y = round((y1 + y2) / 2, y_round)
        subedges[y].append(edge)
    

    for y in subedges:
        y_edges = subedges[y]
        for edge in y_edges:
            [p1, p2] = get_endpoints([edge])
        merge_intervals = merge_y_lines(y_edges)

        y_intervals[y] = merge_intervals

    y_intervals_final = sort_y_intervals(y_intervals)

    return y_intervals_final


# 获取y面
def get_previous_z_bounds(z, z_step, Z_innerbottom, z_levels=None, tol=1e-6):
    if z_levels:
        lower_levels = sorted(
            float(level)
            for level in z_levels
            if float(level) < float(z) - tol
        )
        z_bottom = lower_levels[-1] if lower_levels else Z_innerbottom
        z_bottom = max(Z_innerbottom, z_bottom)
        down_bottom = lower_levels[-2] if len(lower_levels) >= 2 else None
        if down_bottom is not None:
            down_bottom = max(Z_innerbottom, down_bottom)
        return z_bottom, down_bottom

    z_bottom = max(Z_innerbottom, z - z_step)
    down_bottom = max(Z_innerbottom, z - z_step * 2)
    if down_bottom <= Z_innerbottom:
        down_bottom = None
    return z_bottom, down_bottom


def get_y_face(y, z, x_min, x_max, z_step, y_step, y_max, watertightY = False, Z_innerbottom = None, z_levels=None):

    print(y, z, x_min, x_max)

    if y_max - y < y_step:
        y = y_max

    p1 = gp_Pnt(x_min, y, z)
    p2 = gp_Pnt(x_max, y, z)

    z_bottom, down_bottom = get_previous_z_bounds(z, z_step, Z_innerbottom, z_levels)
    p3 = gp_Pnt(x_max, y, z_bottom)
    p4 = gp_Pnt(x_min, y, z_bottom)

    e1 = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
    e2 = BRepBuilderAPI_MakeEdge(p2, p3).Edge()
    e3 = BRepBuilderAPI_MakeEdge(p3, p4).Edge()
    e4 = BRepBuilderAPI_MakeEdge(p4, p1).Edge()
    
    wire = BRepBuilderAPI_MakeWire(e1, e2, e3, e4).Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()

    # faces = [face]

    # aaaaaaaaaaaaaaaaaaaaaaaaaaa
    # TODO

    # 这里会剔除所有和内舱壁定位一致的板
    if int(y) >= y_max - 1e-6:
        return []

    midpoint = [(p1.X() + p2.X() + p3.X() + p4.X()) / 4, 
                (p1.Y() + p2.Y() + p3.Y() + p4.Y()) / 4,
                (p1.Z() + p2.Z() + p3.Z() + p4.Z()) / 4]
    
    face_info = {
        'face': face,
        'midpoint': midpoint,
        'bound': [x_min, x_max, y, z_bottom, z],
        'type': 'watertight' if watertightY else 'outnonwatertight'
    }

    faces = [face_info]
    
    
    if watertightY and down_bottom is not None and down_bottom >= Z_innerbottom:
        p6 = gp_Pnt(x_max, y, down_bottom)
        p5 = gp_Pnt(x_min, y, down_bottom)


        e5 = BRepBuilderAPI_MakeEdge(p4, p5).Edge()
        e6 = BRepBuilderAPI_MakeEdge(p5, p6).Edge()
        e7 = BRepBuilderAPI_MakeEdge(p6, p3).Edge()
        
        wire = BRepBuilderAPI_MakeWire(e3, e5, e6, e7).Wire()
        non_wt_face = BRepBuilderAPI_MakeFace(wire).Face()

        midpoint1 = [(p3.X() + p4.X() + p5.X() + p6.X()) / 4, 
                    (p3.Y() + p4.Y() + p5.Y() + p6.Y()) / 4,
                    (p3.Z() + p4.Z() + p5.Z() + p6.Z()) / 4]

        face_info = {
            'face': non_wt_face,
            'midpoint': midpoint1,
            'bound': [x_min, x_max, y, down_bottom, z_bottom],
            'type': 'downnonwatertight'
        }
        faces.append(face_info)

    return faces
# def get_y_face(y, z, x_min, x_max, z_step, watertightY = False, Z_innerbottom = None):

#     print(y, z, x_min, x_max)
#     p1 = gp_Pnt(x_min, y, z)
#     p2 = gp_Pnt(x_max, y, z)
#     p3 = gp_Pnt(x_max, y, max(Z_innerbottom,z-z_step))
#     p4 = gp_Pnt(x_min, y, max(Z_innerbottom,z-z_step))

#     e1 = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
#     e2 = BRepBuilderAPI_MakeEdge(p2, p3).Edge()
#     e3 = BRepBuilderAPI_MakeEdge(p3, p4).Edge()
#     e4 = BRepBuilderAPI_MakeEdge(p4, p1).Edge()
    
#     wire = BRepBuilderAPI_MakeWire(e1, e2, e3, e4).Wire()
#     face = BRepBuilderAPI_MakeFace(wire).Face()

#     # faces = [face]

#     # aaaaaaaaaaaaaaaaaaaaaaaaaaa
#     # TODO
#     if int(y) > 20370:
#         return []

#     midpoint = [(p1.X() + p2.X() + p3.X() + p4.X()) / 4, 
#                 (p1.Y() + p2.Y() + p3.Y() + p4.Y()) / 4,
#                 (p1.Z() + p2.Z() + p3.Z() + p4.Z()) / 4]
    
#     face_info = {
#         'face': face,
#         'midpoint': midpoint,
#         'bound': [x_min, x_max, y, max(Z_innerbottom,z-z_step), z],
#         'type': 'watertight' if watertightY else 'outnonwatertight'
#     }

#     faces = [face_info]
    
    
#     if watertightY and z - z_step > Z_innerbottom:
#         p6 = gp_Pnt(x_max, y, max(Z_innerbottom, z-z_step * 2))
#         p5 = gp_Pnt(x_min, y, max(Z_innerbottom, z-z_step * 2))


#         e5 = BRepBuilderAPI_MakeEdge(p4, p5).Edge()
#         e6 = BRepBuilderAPI_MakeEdge(p5, p6).Edge()
#         e7 = BRepBuilderAPI_MakeEdge(p6, p3).Edge()
        
#         wire = BRepBuilderAPI_MakeWire(e3, e5, e6, e7).Wire()
#         non_wt_face = BRepBuilderAPI_MakeFace(wire).Face()

#         midpoint1 = [(p3.X() + p4.X() + p5.X() + p6.X()) / 4, 
#                     (p3.Y() + p4.Y() + p5.Y() + p6.Y()) / 4,
#                     (p3.Z() + p4.Z() + p5.Z() + p6.Z()) / 4]

#         face_info = {
#             'face': non_wt_face,
#             'midpoint': midpoint1,
#             'bound': [x_min, x_max, y, max(Z_innerbottom, z-z_step * 2), max(Z_innerbottom, z-z_step)],
#             'type': 'downnonwatertight'
#         }
#         faces.append(face_info)

#     return faces


def build_rect_y_face_info(x_min, x_max, y, z_bottom, z_top, face_type):
    p1 = gp_Pnt(x_min, y, z_top)
    p2 = gp_Pnt(x_max, y, z_top)
    p3 = gp_Pnt(x_max, y, z_bottom)
    p4 = gp_Pnt(x_min, y, z_bottom)

    e1 = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
    e2 = BRepBuilderAPI_MakeEdge(p2, p3).Edge()
    e3 = BRepBuilderAPI_MakeEdge(p3, p4).Edge()
    e4 = BRepBuilderAPI_MakeEdge(p4, p1).Edge()
    
    wire = BRepBuilderAPI_MakeWire(e1, e2, e3, e4).Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()

    return {
        'face': face,
        'midpoint': [(x_min + x_max) / 2, y, (z_bottom + z_top) / 2],
        'bound': [x_min, x_max, y, z_bottom, z_top],
        'type': face_type
    }


def make_y_rect_face(x_min, x_max, y, z_bottom, z_top):
    return build_rect_y_face_info(
        x_min,
        x_max,
        y,
        z_bottom,
        z_top,
        'merged_outer_bottom',
    )['face']


def make_sectioned_y_face_result(shape_iges_path, x_min, x_max, y, z_top):
    _compound, results = make_y_plane_faces_from_igs(
        shape_iges_path,
        [(y, x_min, x_max)],
        z_max=z_top,
    )
    if not results or results[0].get("error") or results[0].get("face") is None:
        print("sectioned Y face error", results[0].get("error") if results else None)
        return None
    return results[0]


def make_sectioned_y_face(shape_iges_path, x_min, x_max, y, z_top):
    result = make_sectioned_y_face_result(
        shape_iges_path,
        x_min,
        x_max,
        y,
        z_top,
    )
    return result["face"] if result is not None else None


def add_outer_bottom_contour(panel, data_root, shape_iges_path, y, xmin, xmax, z_top):
    outer_contour = ET.SubElement(panel, "ocx:OuterContour")
    params = SectionParams(
        input_geometry=shape_iges_path,
        axis='y',
        value=y,
        ymin=None,
        ymax=None,
        zmin=-1000,
        zmax=z_top,
        xmin=xmin,
        xmax=xmax,
        input_unit="mm",
        output_unit="Um",
        samples=500,
        fit_tol=0.0001,
        min_curve_length=0.01,
        duplicate_tol=0.001,
        overlap_tol=0.001,
        connection_tol=0.01,
        endpoint_tol=0.001,
        boundary_tol=1e-10,
        recursive_clip_depth=50,
        export_iges=False,
        export_iges_path="section_curves_y.igs",
        output_xml="debug_output.xml",
    )
    extract_section_curves(params, outer_contour)


def get_outer_bottom_y_panel(lowest_y_reslist, y_max, y_step, tol=1e-3):
    candidates = [
        (y, xmin, xmax)
        for (y, xmin, xmax) in lowest_y_reslist
        if y <= y_max - y_step + tol
    ]
    if not candidates:
        return None
    return max(candidates, key=lambda item: item[0])


def find_outer_bottom_upper_face(all_y_face, bottom_panel, z_innerbottom, tol=1.0):
    if bottom_panel is None:
        return None

    bottom_y, bottom_xmin, bottom_xmax = bottom_panel
    candidates = []
    for face_info in all_y_face:
        x_min, x_max, y, z_bottom, z_top = face_info['bound']
        if abs(y - bottom_y) > tol:
            continue
        if abs(z_bottom - z_innerbottom) > tol:
            continue

        overlap = min(x_max, bottom_xmax) - max(x_min, bottom_xmin)
        if overlap > tol:
            candidates.append((overlap, x_max - x_min, face_info))

    if not candidates:
        return None
    return max(candidates, key=lambda data: (data[0], data[1]))[2]


def find_outer_bottom_split_item(faces_split, bottom_panel, tol=1.0):
    if bottom_panel is None:
        return None

    _bottom_y, bottom_xmin, bottom_xmax = bottom_panel
    candidates = []
    for item in faces_split:
        subx_min, subx_max = item[1]
        overlap = min(subx_max, bottom_xmax) - max(subx_min, bottom_xmin)
        if overlap > tol:
            candidates.append((overlap, subx_max - subx_min, item))

    if not candidates:
        return None
    return max(candidates, key=lambda data: (data[0], data[1]))[2]


def get_lowest_z_on_y_panel(igszquery, x_min, x_max, y, sample_count=5, fallback=0.0):
    z_values = []
    if sample_count <= 1:
        xs = [(x_min + x_max) / 2]
    else:
        xs = [
            x_min + (x_max - x_min) * i / (sample_count - 1)
            for i in range(sample_count)
        ]

    for x in xs:
        z_hits = igszquery(x, y)
        if z_hits:
            z_values.append(min(z_hits))

    if not z_values:
        return fallback
    return min(z_values)


Y_OPENING_LENGTH_MM = 800.0
Y_OPENING_RADIUS_MM = 300.0
Y_OPENING_STIFFENER_CLEARANCE_MM = 15.0
Y_OCX_COORDINATE_SCALE = 0.001
Y_OCX_COORDINATE_UNIT = "Um"


def get_lower_y_panel_opening_cells(
    x_min,
    x_max,
    y,
    z_top,
    x_list,
    first_stiffener_z,
    hull_bottom_z_func=None,
    opening_radius=Y_OPENING_RADIUS_MM,
    tol=1e-3,
):
    """Return complete X-grid cells that can receive one lower Y-panel hole."""
    x_values = sorted(set(float(value) for value in x_list))
    cells = []
    for cell_x_min, cell_x_max in zip(x_values[:-1], x_values[1:]):
        if cell_x_min < x_min - tol or cell_x_max > x_max + tol:
            continue

        center_x = 0.5 * (cell_x_min + cell_x_max)
        local_bottom_z = 0.0
        if hull_bottom_z_func is not None:
            queried_z = hull_bottom_z_func(center_x, y)
            if queried_z is None:
                continue
            local_bottom_z = float(queried_z)

        if z_top - local_bottom_z < 2.0 * opening_radius - tol:
            continue

        center_z = (
            first_stiffener_z
            + Y_OPENING_STIFFENER_CLEARANCE_MM
            + opening_radius
        )
        cells.append({
            "x_min": cell_x_min,
            "x_max": cell_x_max,
            "z_min": 0.0,
            "z_max": z_top,
            "center": (center_x, center_z),
        })
    return cells


def add_y_panel_igs_openings(
    result,
    opening_cells,
    capsule_length=Y_OPENING_LENGTH_MM,
    capsule_radius=Y_OPENING_RADIUS_MM,
):
    """Cut IGS holes and return only cells whose holes were cut successfully."""
    if not opening_cells:
        return []

    holes = add_capsule_holes_to_y_plane_result(
        result,
        centers=[cell["center"] for cell in opening_cells],
        capsule_length=capsule_length,
        capsule_radius=capsule_radius,
    )
    errors = [hole["error"] for hole in holes if hole["error"]]
    if errors:
        raise RuntimeError("; ".join(errors))
    return [
        cell
        for cell, hole in zip(opening_cells, holes)
        if hole.get("error") is None
    ]


def add_merged_y_panel_igs_openings(
    merged_result,
    merged_face,
    x_min,
    x_max,
    y,
    seam_z,
    x_list,
    first_stiffener_z,
    hull_bottom_z_func,
):
    """Cut holes in the final merged lower region, using its final X range."""
    opening_cells = get_lower_y_panel_opening_cells(
        x_min,
        x_max,
        y,
        seam_z,
        x_list,
        first_stiffener_z,
        hull_bottom_z_func=hull_bottom_z_func,
    )
    opening_result = merged_result
    if opening_result is None:
        opening_result = {
            "face": merged_face,
            "boundary_wire": merged_face,
            "xmin": x_min,
            "xmax": x_max,
            "y": y,
            "z_max": seam_z,
        }

    successful_cells = add_y_panel_igs_openings(
        opening_result,
        opening_cells,
    )
    return opening_result["face"], successful_cells


def _y_ocx_tag(name):
    return "{{{}}}{}".format(OCX_NS, name)


def _y_local_name(tag):
    return tag.rsplit("}", 1)[-1].split(":")[-1]


def _y_number_text(value):
    value = float(value)
    if abs(value) < 5e-13:
        value = 0.0
    return "{:.12g}".format(value)


def _y_guid():
    return str(uuid.uuid4())


def _append_y_ocx_point(parent, name, point):
    point_node = ET.SubElement(parent, _y_ocx_tag(name))
    for axis, value in zip(("X", "Y", "Z"), point):
        ET.SubElement(
            point_node,
            _y_ocx_tag(axis),
            {
                "numericvalue": _y_number_text(
                    value * Y_OCX_COORDINATE_SCALE
                ),
                "unit": Y_OCX_COORDINATE_UNIT,
            },
        )


def _take_y_ocx_id():
    global start_id
    value = start_id
    start_id += 1
    return value


def _get_or_create_y_refplane(container, axis, value):
    scaled_value = float(value) / 1000.0
    refname = axis + str(scaled_value)
    if refname in ref_dict:
        return ref_dict[refname]

    refid = "nplcid{}".format(_take_y_ocx_id())
    plane = ET.SubElement(
        container,
        "ocx:RefPlane",
        {"id": refid, "name": refname},
    )
    ET.SubElement(
        plane,
        "ocx:ReferenceLocation",
        {
            "numericvalue": _y_number_text(
                scaled_value
            ),
            "unit": Y_OCX_COORDINATE_UNIT,
        },
    )
    ref_dict[refname] = refid
    return refid


def _get_or_create_y_cutby(panel):
    nodes = [
        child for child in list(panel)
        if _y_local_name(child.tag) == "CutBy"
    ]
    if len(nodes) > 1:
        raise ValueError("A panel must not contain more than one ocx:CutBy.")
    if nodes:
        return nodes[0]

    cutby = ET.Element(_y_ocx_tag("CutBy"))
    insert_at = len(panel)
    for index, child in enumerate(list(panel)):
        if _y_local_name(child.tag) == "watertight":
            insert_at = index
            break
    panel.insert(insert_at, cutby)
    return cutby


def _append_y_ocx_line(composite, line_id, start, end):
    line = ET.SubElement(
        composite,
        _y_ocx_tag("Line3D"),
        {
            "id": "nplcid{}".format(line_id),
            _y_ocx_tag("GUIDRef"): _y_guid(),
        },
    )
    _append_y_ocx_point(line, "StartPoint", start)
    _append_y_ocx_point(line, "EndPoint", end)


def _append_y_ocx_arc(composite, arc_id, start, middle, end):
    arc = ET.SubElement(
        composite,
        _y_ocx_tag("CircumArc3D"),
        {
            "id": "nplcid{}".format(arc_id),
            _y_ocx_tag("GUIDRef"): _y_guid(),
        },
    )
    _append_y_ocx_point(arc, "StartPoint", start)
    _append_y_ocx_point(arc, "IntermediatePoint", middle)
    _append_y_ocx_point(arc, "EndPoint", end)


def append_y_panel_ocx_openings(
    panel,
    opening_cells,
    y,
    xrefplanes,
    zrefplanes,
    opening_length=Y_OPENING_LENGTH_MM,
    opening_radius=Y_OPENING_RADIUS_MM,
):
    """Write Y-plane holes using the CutBy/InnerContour OCX structure."""
    if not opening_cells:
        return

    cutby = _get_or_create_y_cutby(panel)
    half_straight = opening_length / 2.0 - opening_radius
    opening_height = opening_radius * 2.0

    for cell in opening_cells:
        center_x, center_z = cell["center"]
        inner_id = _take_y_ocx_id()
        curve_ids = [_take_y_ocx_id() for _ in range(4)]
        composite_id = _take_y_ocx_id()
        x_ref_id = _get_or_create_y_refplane(
            xrefplanes, "X", cell["x_min"]
        )
        z_ref_id = _get_or_create_y_refplane(
            zrefplanes, "Z", cell["z_min"]
        )

        center = (center_x, y, center_z)
        center_text = " ".join(
            _y_number_text(value * Y_OCX_COORDINATE_SCALE)
            for value in center
        )
        inner = ET.Element(
            _y_ocx_tag("InnerContour"),
            {
                "openingName": "HO{}x{}".format(
                    _y_number_text(opening_length),
                    _y_number_text(opening_height),
                ),
                "openingType": "NormalOpening",
                "URefId": x_ref_id,
                "UOffset": _y_number_text(center_x - cell["x_min"]),
                "VRefId": z_ref_id,
                "VOffset": _y_number_text(center_z - cell["z_min"]),
                "UDirection": "1 0 0",
                "VDirection": "0 0 1",
                "AxisAngle": "90",
                "CenterPoint": center_text,
                "id": str(inner_id),
                _y_ocx_tag("GUIDRef"): _y_guid(),
            },
        )
        composite = ET.SubElement(
            inner,
            _y_ocx_tag("CompositeCurve3D"),
            {
                "id": "nplcid{}".format(composite_id),
                _y_ocx_tag("GUIDRef"): _y_guid(),
            },
        )

        top_left = (
            center_x - half_straight,
            y,
            center_z + opening_radius,
        )
        top_right = (
            center_x + half_straight,
            y,
            center_z + opening_radius,
        )
        right_tip = (center_x + opening_length / 2.0, y, center_z)
        bottom_right = (
            center_x + half_straight,
            y,
            center_z - opening_radius,
        )
        bottom_left = (
            center_x - half_straight,
            y,
            center_z - opening_radius,
        )
        left_tip = (center_x - opening_length / 2.0, y, center_z)

        _append_y_ocx_line(
            composite, curve_ids[0], top_left, top_right
        )
        _append_y_ocx_arc(
            composite,
            curve_ids[1],
            top_right,
            right_tip,
            bottom_right,
        )
        _append_y_ocx_line(
            composite, curve_ids[2], bottom_right, bottom_left
        )
        _append_y_ocx_arc(
            composite,
            curve_ids[3],
            bottom_left,
            left_tip,
            top_left,
        )

        parameters = ET.SubElement(
            inner, _y_ocx_tag("OpeningParameters")
        )
        for name, value in (
            ("Pub_DS_W", opening_length),
            ("Pub_DS_H", opening_height),
        ):
            ET.SubElement(
                parameters,
                _y_ocx_tag("OpeningParameter"),
                {
                    "name": name,
                    "value": _y_number_text(
                        value * Y_OCX_COORDINATE_SCALE
                    ),
                    "unit": Y_OCX_COORDINATE_UNIT,
                },
            )
        cutby.append(inner)


def append_merged_y_panel_seam(panel, x_min, x_max, y, z):
    """Write the original upper/lower plate boundary on the merged OCX panel."""
    watertight = ET.Element("ocx:watertight", {"edgeCount": "1"})
    panel_id = panel.get("id")
    line_id = "watertight_edge_1"
    if panel_id:
        line_id = "{}_{}".format(panel_id, line_id)
    line = ET.SubElement(
        watertight,
        _y_ocx_tag("Line3D"),
        {"id": line_id},
    )
    _append_y_ocx_point(line, "StartPoint", (x_min, y, z))
    _append_y_ocx_point(line, "EndPoint", (x_max, y, z))
    panel.append(watertight)
    return watertight


def get_lower_panel_stiff_zs(
    y,
    y_start,
    lt_spacings_list_1_3,
    lt_spacings_list_1_4,
    lt_spacings_list_2_5,
):
    if y == y_start:
        spacing_list = lt_spacings_list_1_3
    elif y == 0:
        spacing_list = lt_spacings_list_2_5
    else:
        spacing_list = lt_spacings_list_1_4

    stiff_zs = []
    current_z = 0
    for spacing in spacing_list[:-1]:
        current_z += spacing
        stiff_zs.append(current_z)
    return stiff_zs


def add_merged_panel_stiffeners(
    panel,
    out_idlist,
    compound,
    builder,
    merged_result,
    x_min,
    x_max,
    y,
    merged_z_bottom,
    upper_z_bottom,
    z_top,
    stiff_K,
    lower_stiff_zs,
    tol=1e-3,
):
    upper_dz = (z_top - upper_z_bottom) / stiff_K
    upper_stiff_zs = [
        upper_z_bottom + i * upper_dz
        for i in range(1, stiff_K)
    ]

    stiff_zs = []
    for z in sorted(lower_stiff_zs + upper_stiff_zs):
        if z <= merged_z_bottom + tol or z >= z_top - tol:
            continue
        if stiff_zs and abs(z - stiff_zs[-1]) <= tol:
            continue
        stiff_zs.append(z)

    if merged_result is not None:
        lines = add_z_lines_to_y_plane_result(
            merged_result,
            stiff_zs,
            compound,
        )
    else:
        lines = []
        for z in stiff_zs:
            edge = BRepBuilderAPI_MakeEdge(
                gp_Pnt(x_min, y, z),
                gp_Pnt(x_max, y, z),
            ).Edge()
            builder.Add(compound, edge)
            lines.append({
                "z": z,
                "start": (x_min, y, z),
                "end": (x_max, y, z),
                "error": None,
            })

    for stiff in lines:
        if stiff.get("error"):
            print("merged Y stiffener error", stiff["z"], stiff["error"])
            continue

        start = stiff["start"]
        end = stiff["end"]
        z = stiff["z"]
        ref_info = [[out_idlist[-2], z - merged_z_bottom]]
        add_StiffenedBy(
            panel,
            [start[0] / 1000.0, start[1] / 1000.0, start[2] / 1000.0],
            [end[0] / 1000.0, end[1] / 1000.0, end[2] / 1000.0],
            ref_info,
        )


# 纵桁间距
def get_y_step(xmin, xmax,y_step_range):

    y_step = 0
    for n in range(1,10):
        y_step = (xmax-xmin) / n
        if y_step_range[0] <= y_step <= y_step_range[1]:
            break
    
    return y_step

def subtract_x_segments(segment, covered_segments, tol=1e-3):
    remains = [segment]

    for cover_start, cover_end in covered_segments:
        next_remains = []
        for cur_start, cur_end in remains:
            if cover_end <= cur_start + tol or cover_start >= cur_end - tol:
                next_remains.append((cur_start, cur_end))
                continue

            left = (cur_start, min(cover_start, cur_end))
            right = (max(cover_end, cur_start), cur_end)
            if left[1] - left[0] > tol:
                next_remains.append(left)
            if right[1] - right[0] > tol:
                next_remains.append(right)
        remains = next_remains

        if not remains:
            break

    return remains


def remove_dupl_face(all_y_face):
    new_all_y_face = []

    order = ["watertight","downnonwatertight","outnonwatertight"]
    order_map = {v: i for i, v in enumerate(order)}
    #　all_y_face.sort(key=lambda x: order_map[x["type"]])
    # 827
    all_y_face.sort(
        key=lambda x: (
            0 if "non" not in x["type"] else 1,
            -x["bound"][4] if "non" in x["type"] else 0,
            order_map[x["type"]]
        )
    )
    # covered_by_layer = defaultdict(list)
    # 828
    watertight_by_layer = defaultdict(list)
    nonwatertight_by_y = defaultdict(list)

    for i, face_info in enumerate(all_y_face):
        not_repeat = True

        for j in range(0, i):
            repeat = True
            for coord1, coord2 in zip(face_info['midpoint'], all_y_face[j]['midpoint']):
                repeat = repeat and (abs(coord1 - coord2) < 1e-3)
            if repeat:
                not_repeat =False
                break

        if not not_repeat:
            continue

        x_min, x_max, y, z_bottom, z_top = face_info['bound']
        layer_key = (round(y, 3), round(z_bottom, 3), round(z_top, 3))
        y_key = round(y, 3)
        is_nonwatertight = "non" in face_info["type"]
        convered_segements = list(watertight_by_layer[layer_key])
        
        if is_nonwatertight:
            convered_segements.extend(nonwatertight_by_y[y_key])

        remains = subtract_x_segments(
            (min(x_min, x_max), max(x_min, x_max)),
            # covered_by_layer[layer_key],
            convered_segements,
        )

        target_segments = (
            nonwatertight_by_y[y_key]
            if is_nonwatertight
            else watertight_by_layer[layer_key]
        )

        for subx_min, subx_max in remains:
            if abs(subx_min - x_min) < 1e-3 and abs(subx_max - x_max) < 1e-3:
                new_face_info = face_info
            else:
                new_face_info = build_rect_y_face_info(
                    subx_min,
                    subx_max,
                    y,
                    z_bottom,
                    z_top,
                    face_info['type'],
                )

            new_all_y_face.append(new_face_info)
            # covered_by_layer[layer_key].append((subx_min, subx_max))
            target_segments.append((subx_min, subx_max))

    return new_all_y_face


def find_point_connection_patch_bounds(
    emitted_y_panels,
    bottom_ribs,
    top_ribs,
    x_min_limit=None,
    x_max_limit=None,
    top_rib_switch_z=22565.0,
    tol=1e-3,
):
    """Find rib-bay rectangular patches for final Y panels touching at one point."""
    patch_bounds = []
    seen_contacts = set()

    def normalized_face(face_info):
        x_min, x_max = sorted(face_info['bound'][:2])
        z_min, z_max = sorted(face_info['bound'][3:5])
        return {
            'x_min': x_min,
            'x_max': x_max,
            'y': face_info['bound'][2],
            'z_min': z_min,
            'z_max': z_max,
            'type': face_info.get('type', ''),
        }

    def get_rib_bay(contact_x, rib_positions, other_x_center):
        positions = [float(x) for x in (rib_positions or [])]
        if x_min_limit is not None:
            positions.append(float(x_min_limit))
        if x_max_limit is not None:
            positions.append(float(x_max_limit))
        positions = sorted(set(
            x for x in positions
            if (x_min_limit is None or x >= x_min_limit - tol)
            and (x_max_limit is None or x <= x_max_limit + tol)
        ))
        if len(positions) < 2:
            return None

        for left, right in zip(positions, positions[1:]):
            if left + tol < contact_x < right - tol:
                return left, right

        boundary_index = next(
            (
                index
                for index, value in enumerate(positions)
                if abs(value - contact_x) <= tol
            ),
            None,
        )
        if boundary_index is None:
            return None
        if other_x_center > contact_x + tol and boundary_index < len(positions) - 1:
            return positions[boundary_index], positions[boundary_index + 1]
        if other_x_center < contact_x - tol and boundary_index > 0:
            return positions[boundary_index - 1], positions[boundary_index]
        return None

    for first_index, first in enumerate(emitted_y_panels):
        first_data = normalized_face(first)

        for second in emitted_y_panels[first_index + 1:]:
            second_data = normalized_face(second)

            if abs(first_data['y'] - second_data['y']) > tol:
                continue
            if (
                'non' not in first_data['type']
                and 'non' not in second_data['type']
            ):
                continue

            x_overlap = (
                min(first_data['x_max'], second_data['x_max'])
                - max(first_data['x_min'], second_data['x_min'])
            )
            z_overlap = (
                min(first_data['z_max'], second_data['z_max'])
                - max(first_data['z_min'], second_data['z_min'])
            )
            if abs(x_overlap) > tol or abs(z_overlap) > tol:
                continue

            contact_x = (
                max(first_data['x_min'], second_data['x_min'])
                + min(first_data['x_max'], second_data['x_max'])
            ) / 2.0
            contact_z = (
                max(first_data['z_min'], second_data['z_min'])
                + min(first_data['z_max'], second_data['z_max'])
            ) / 2.0

            # 补板始终落在几何位置较低的一层；上层仅用于确定接触点所在侧。
            carrier, other = sorted(
                (first_data, second_data),
                key=lambda data: (data['z_min'], data['z_max']),
            )

            rib_positions = (
                top_ribs
                if top_ribs and carrier['z_max'] > top_rib_switch_z + tol
                else bottom_ribs
            )
            rib_bay = get_rib_bay(
                contact_x,
                rib_positions,
                (other['x_min'] + other['x_max']) / 2.0,
            )
            if rib_bay is None:
                continue
            patch_x_min, patch_x_max = rib_bay
            patch_z_min = carrier['z_min']
            patch_z_max = carrier['z_max']

            already_covered = any(
                abs(data['y'] - carrier['y']) <= tol
                and data['x_min'] <= patch_x_min + tol
                and data['x_max'] >= patch_x_max - tol
                and data['z_min'] <= patch_z_min + tol
                and data['z_max'] >= patch_z_max - tol
                for data in map(normalized_face, emitted_y_panels)
            )
            if already_covered:
                continue

            contact_key = (
                round(carrier['y'], 3),
                round(contact_x, 3),
                round(contact_z, 3),
            )
            if contact_key in seen_contacts:
                continue
            seen_contacts.add(contact_key)
            patch_bounds.append([
                patch_x_min,
                patch_x_max,
                carrier['y'],
                patch_z_min,
                patch_z_max,
            ])

    return sorted(
        patch_bounds,
        key=lambda bound: (bound[2], bound[0], bound[3]),
    )


def is_point_connection_patch_inside_hull(
    patch_bound,
    hull_bottom_z_func,
    sample_count=9,
    tol=1e-3,
):
    """Return True only when the complete patch is on or above the hull shell."""
    x_min, x_max, y, z_bottom, _ = patch_bound
    if x_max - x_min <= tol:
        return False

    sample_count = max(2, int(sample_count))
    for index in range(sample_count):
        x = x_min + (x_max - x_min) * index / (sample_count - 1)
        shell_z = hull_bottom_z_func(x, y)
        if shell_z is None or z_bottom < shell_z - tol:
            return False

    return True


def make_face_with_slot_hole(
    xmin: float,
    xmax: float,
    y: float,
    zbottom: float,
    ztop: float,
    slot_cx,
    slot_cz,
    slot_length,
    slot_radius
):

    # if xmin >= xmax:
    #     raise ValueError("xmin 必须 < xmax")
    # if zbottom >= ztop:
    #     raise ValueError("zbottom 必须 < ztop")
    # if minor_radius <= 0 or major_radius <= 0:
    #     raise ValueError("椭圆半轴必须 > 0")
    # if major_radius < minor_radius:
    #     raise ValueError("major_radius 必须 >= minor_radius")



    half_len = slot_length / 2.0
    half_straight = half_len - slot_radius

    left_cx = slot_cx - half_straight
    right_cx = slot_cx + half_straight




    # -------------------------
    # 1) 外矩形轮廓
    # 板位于 y = const 平面，点按 XZ 平面中的矩形给出
    # -------------------------
    p1 = gp_Pnt(xmin, y, zbottom)
    p2 = gp_Pnt(xmax, y, zbottom)
    p3 = gp_Pnt(xmax, y, ztop)
    p4 = gp_Pnt(xmin, y, ztop)

    e1 = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
    e2 = BRepBuilderAPI_MakeEdge(p2, p3).Edge()
    e3 = BRepBuilderAPI_MakeEdge(p3, p4).Edge()
    e4 = BRepBuilderAPI_MakeEdge(p4, p1).Edge()

    outer_wire_builder = BRepBuilderAPI_MakeWire()
    outer_wire_builder.Add(e1)
    outer_wire_builder.Add(e2)
    outer_wire_builder.Add(e3)
    outer_wire_builder.Add(e4)
    outer_wire = outer_wire_builder.Wire()


    left_top = gp_Pnt(left_cx, y, slot_cz + slot_radius)
    left_bottom = gp_Pnt(left_cx, y, slot_cz - slot_radius)
    right_top = gp_Pnt(right_cx, y, slot_cz + slot_radius)
    right_bottom = gp_Pnt(right_cx, y, slot_cz - slot_radius)

    left_mid = gp_Pnt(left_cx - slot_radius, y, slot_cz)
    right_mid = gp_Pnt(right_cx + slot_radius, y, slot_cz)   


    left_arc = GC_MakeArcOfCircle(left_top, left_mid, left_bottom).Value()
    right_arc = GC_MakeArcOfCircle(right_top, right_mid, right_bottom).Value()

    left_arc_edge = BRepBuilderAPI_MakeEdge(left_arc).Edge()
    bottom_edge = BRepBuilderAPI_MakeEdge(left_bottom, right_bottom).Edge()
    right_arc_edge = BRepBuilderAPI_MakeEdge(right_arc).Edge()
    top_edge = BRepBuilderAPI_MakeEdge(right_top, left_top).Edge()

    slot_wire_builder = BRepBuilderAPI_MakeWire()
    slot_wire_builder.Add(left_arc_edge)
    slot_wire_builder.Add(bottom_edge)
    slot_wire_builder.Add(right_arc_edge)
    slot_wire_builder.Add(top_edge)
    slot_wire = slot_wire_builder.Wire()

    face_builder = BRepBuilderAPI_MakeFace(outer_wire)
    face_builder.Add(slot_wire)
    hole_face = face_builder.Face()

    slot_params = {
        "center": (slot_cx, y, slot_cz),
        "slot_length": slot_length,
        "slot_radius": slot_radius,
        "left_center": (left_cx, y, slot_cz),
        "right_center": (right_cx, y, slot_cz),
    }

    return hole_face, slot_params


def create_panel(vessel, frametables, x_min, x_max, y,  z_bottom, z_top, type, keep_zbottom = True, shellline = False, face_info = None):

    # # TODO
    # if y == 20160 and z_bottom == 2300 and x_min > 121340 and x_max < 232010:
    #     print(x_min, x_max, y,  z_bottom, z_top)

    xrefplanes = frametables.findall("ocx:XRefPlanes", NS)[0]
    yrefplanes = frametables.findall("ocx:YRefPlanes", NS)[0]
    zrefplanes = frametables.findall("ocx:ZRefPlanes", NS)[0]


    newy = float(y) / 1000.0
    refname = 'Y' + str(newy)


    global start_id
    panel = ET.SubElement(vessel, "ocx:Panel", 
                                attrib={"id": 'nplcid'+str(start_id), 
                                "name":'Y' + str(int(y)),
                                "ocx:functiontype": type,
                                "ocx:tightness": 'WaterTight' if face_info["type"]=='watertight' or type == "Girder" else 'NonTight'})
    start_id += 1

    ET.SubElement(panel, "Description").text = type

    newy = float(y) / 1000.0
    refname = 'Y' + str(newy)

    # xmin, xmax, y, z_min, zmax
    out_idlist = []

    if refname in ref_dict:
        Yrefid = ref_dict[refname]
    else:
        Yrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                              attrib={"id": Yrefid, "name": refname})
        ref_dict[refname] = Yrefid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newy),"unit":"Um"})

    # Y所在无限面
    UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
    ET.SubElement(UG, "ocx:GridRef", 
                    attrib={"refid": Yrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
    
    # 容器--->panel--->limitedby
    limited = ET.SubElement(panel, "ocx:LimitedBy")

    if shellline:
        ET.SubElement(limited, "ocx:shellline", 
                        attrib={"refid": Yrefid,
                        "ocx:refType": "ocx:GridRef"
                        })

    # 登记 X/Z 边界参考面（供 ref_dict/out_idlist 使用），不写入 LimitedBy
    for x in [x_min, x_max]:
        newx = float(x) / 1000.0
        refname = 'X' + str(newx)
        if refname in ref_dict:
            Xrefid = ref_dict[refname]
        else:
            Xrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                attrib={"id": Xrefid, "name": refname})
            ref_dict[refname] = Xrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newx),"unit":"Um"})
        ET.SubElement(limited, "ocx:GridRef", 
                        attrib={"refid": Xrefid,
                        "ocx:refType": "ocx:GridRef"
                        })
        out_idlist.append(Xrefid)

    out_idlist.append(Yrefid)

    zcands = [z_bottom, z_top] if keep_zbottom else [z_top]
    for z in [z_bottom, z_top]:
        newz = float(z) / 1000.0
        refname = 'Z' + str(newz)
        if refname in ref_dict:
            Zrefid = ref_dict[refname]
        else:
            Zrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                                attrib={"id": Zrefid, "name": refname})
            ref_dict[refname] = Zrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newz),"unit":"Um"})
        if z in zcands:
            ET.SubElement(limited, "ocx:GridRef", 
                            attrib={"refid": Zrefid,
                            "ocx:refType": "ocx:GridRef"
                            })
        out_idlist.append(Zrefid)
        
    return panel, out_idlist


def expand3Dpoint(line, name, point, ref = None, last_stiffener_id = None):

    global start_id
    if ref is not None:
        if ref['type'] == 'stiffener':
            ref_id = last_stiffener_id
            node = ET.SubElement(line, 'ocx:'+ name, attrib={'refid': ref_id, 'parameter': str(ref['parameter'] / 1000.0)})
        elif ref['type'] == 'stiffener2panel':
            node = ET.SubElement(line, 'ocx:'+ name, attrib={'refid': ref['refid'], 'parameter': str(ref['parameter'] / 1000.0),
                                                             'refid1': ref['refid1'], 'parameter1': str(ref['parameter1'] / 1000.0)})
        else:
            ref_name = ref['type'] + str(ref['value'] / 1000.0)
            ref_id = ref_dict[ref_name]
            node = ET.SubElement(line, 'ocx:'+ name, attrib={'refid': ref_id, 'parameter': str(ref['parameter'] / 1000.0)})
        
    else:
        node = ET.SubElement(line, 'ocx:'+ name)

    point = [round(i, 5) for i in point]

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})


def add_StiffenedBy(panel, p1, p2, ref_info):
    global start_id
    StiffenedBylist = panel.findall("ocx:StiffenedBy")

    if len(StiffenedBylist) == 0:
        StiffenedBy = ET.SubElement(panel, "ocx:StiffenedBy")
    else:
        StiffenedBy = StiffenedBylist[0]



    stiffener_id = 'nplcid'+str(start_id)


    if len(ref_info) == 1:
        Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                            attrib={"id": stiffener_id, 
                                    "name":'PlatFormLongStiffener'})
            
        start_id += 1

        TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")

        lineid = 'nplcid'+str(start_id)
        line = ET.SubElement(TraceLine, "ocx:Line3D", attrib={"id": lineid,
                                                              "refid": ref_info[0][0],
                                                                "parameter": str(ref_info[0][1]  / 1000.0 )})
        start_id += 1


        expand3Dpoint(line, 'StartPoint', p1)
        expand3Dpoint(line, 'EndPoint', p2)
    else:
        Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                            attrib={"id": stiffener_id, 
                                    "name":'PlatFormLongStiffener'})
            
        start_id += 1

        TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")

        lineid = 'nplcid'+str(start_id)
        line = ET.SubElement(TraceLine, "ocx:Line3D", attrib={"id": lineid})
        start_id += 1

        ref = {
                'type':'stiffener2panel',
                'refid': ref_info[0][0],
                'parameter': ref_info[0][1],
                'refid1': ref_info[0][2],
                'parameter1': ref_info[0][3]
        }
        expand3Dpoint(line, 'StartPoint', p1, ref)

        ref = {
                'type':'stiffener2panel',
                'refid': ref_info[1][0],
                'parameter': ref_info[1][1],
                'refid1': ref_info[1][2],
                'parameter1': ref_info[1][3]
        }
        expand3Dpoint(line, 'EndPoint', p2, ref)

    return lineid


# TODO  需要添加参考信息
def add_Y_template(panel, edges_info, last_stiffener_id =None):
    global start_id

    # LimitedBy = panel.findall("ocx:LimitedBy", NS)[0]
    LimitedBy = panel.findall("ocx:LimitedBy")[0]

    # print(LimitedBy)
    # Ytemplate
    Y_template = ET.SubElement(LimitedBy, "ocx:FreeEdgeCurve3D", attrib={'id': "nplcid" + str(start_id), 'name': "Y"})
    start_id += 1

    CompositeCurve3D = ET.SubElement(Y_template, "ocx:CompositeCurve3D", attrib={'id': "nplcid" + str(start_id)})
    start_id += 1

    for edge_info in edges_info:
        if edge_info['type'] == "line":

            if 'ref' in edge_info.keys():
                ref_info = edge_info['ref']


                
                if 'line' in ref_info.keys():
                    if ref_info['line']['type'] == 'stiffener':

                        # TODO
                        # 本来应该参考斜筋，，，，，，处理无筋引用的情况
                        if last_stiffener_id != None:
                            ref_id = last_stiffener_id
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id), "refid": ref_id, "parameter": str(ref_info['line']['parameter'] / 1000.0 if type(ref_info['line']['parameter']) is not str else ref_info['line']['parameter'])})
                        else:
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id)})
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])      
                           
                    else:
                        ref_name = ref_info['line']['type'] + str(ref_info['line']['value'] / 1000.0)
                        ref_id = ref_dict[ref_name]
                        line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id), "refid": ref_id, "parameter": str(ref_info['line']['parameter'] / 1000.0 if type(ref_info['line']['parameter']) is not str else ref_info['line']['parameter'])})
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])
                else:
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'], ref_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'], ref_info['end'])

        

        if edge_info['type'] == "arc":
            if 'ref' in edge_info.keys():
                line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id), 'radius': str(edge_info['ref']['parameter'] / 1000.0)})
                start_id += 1
                expand3Dpoint(line, 'StartPoint', edge_info['start'])
                expand3Dpoint(line, 'EndPoint', edge_info['end'])
                expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
            else:
                line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id)})
                start_id += 1
                expand3Dpoint(line, 'StartPoint', edge_info['start'])
                expand3Dpoint(line, 'EndPoint', edge_info['end'])
                expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])

# --------------------------------------------------------------------------------------------------------

def generate_y(
                # 0.5 双层底高度
                Z_innerbottom = 2300,
                # 1.3 纵骨间距2（水密）
                lt_nums_1_3 = 3,
                lt_spacing_1_3 = None,
                lt_spacings_list_1_3 = None,
                # 1.4 纵骨间距2（非水密）
                lt_nums_1_4 = 3,
                lt_spacing_1_4 = None,
                lt_spacings_list_1_4 = None,

                # 2.4 纵骨间距2（水密）
                lt_nums_2_4 = 3,
                lt_spacing_2_4 = None,
                lt_spacings_list_2_4 = None,


                # 2.5 纵骨间距2（非水密）
                lt_nums_2_5 = 3,
                lt_spacing_2_5 = None,
                lt_spacings_list_2_5  = None,
                

                y_step = 2520,
                z_step = 2895,
                # y_step = 4000,
                # z_step = 3000

                # 
                y_start = 2730,

                # 所有肋位
                bottom_xlist = None, 
                top_xlist = None, 
                input_ocx_path = None,
                output_ocx_path = None,
                y_stiff_list = None,
                xstart = None,
                xend = None,
                z_second = None,
                shape_iges_path = None,
                water_tank_iges_path = None,
               ):

    # json_path = "dk2_sections.json"
    # shape_iges_path = "shape.igs"

    data_root = 'data'

    json_path = os.path.join(data_root, r"stepinfo/dk2_sections.json")
    shape_iges_path = shape_iges_path or "shape_3.igs"
    if os.path.isabs(shape_iges_path) or os.path.dirname(shape_iges_path):
        shape_iges_path = os.path.normpath(shape_iges_path)
    else:
        shape_iges_path = os.path.join(data_root, shape_iges_path)
    output_path = output_ocx_path or os.path.join(data_root, "ocx_with_Y.3docx")
    output_igs_path = os.path.join(data_root, "y_faces_refined.igs")
    ocx_path = input_ocx_path or os.path.join(data_root, r'tmp.3docx')


    global ref_dict, start_id
    ref_dict = {}
    # 内底板下需要添加的纵桁
    y_cands = defaultdict(int)

    json_path2 =os.path.join(data_root, 'stepinfo/steps_result.json')
    y_max = get_max_y(json_path2)
    


    TOL = 1e-6

    # TODO
    # # 0 纵桁间距
    # y_step_default = 2520.0
    # y_step_range = [2500.0,2800.0]
    # z_step = 2895.0

    # data_root = 'data'
    # with open(os.path.join(data_root, "FR_info.json"), 'r', encoding='utf-8') as f:
    #     bottom_fr = json.load(f)
    # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    # with open(os.path.join(data_root, "FR_info_top.json"), 'r', encoding='utf-8') as f:
    #     top_fr = json.load(f)
    # print(f"📌 Loaded {len(top_fr)} top_fr")

    # bottom_list = []
    # top_list = []
    # for fr in bottom_fr:
    #     bottom_list.append(fr.get("X_sum"))
    # for fr in top_fr:
    #     top_list.append(fr.get("X_sum"))
    bottom_list = bottom_xlist
    top_list = top_xlist

    bottom_list.sort()
    top_list.sort()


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

    groups.sort(key=lambda g: g["yz_x"][0])
    bottom_edges = []

    all_z = sorted({sec["z"] for g in groups for sec in g["sections"]})
    # print(all_z)

    # 生成台阶底边
    for z in all_z:
        process_z_section(z, groups, bottom_edges, result_value, bottom_list, top_list)

    # print(len(bottom_edges))

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    # for edge in bottom_edges:
    #     builder.Add(compound, edge)

    # 按照高度划分线
    bottom_edges_groupbyZ = split_edges_by_z(bottom_edges)

    # print(bottom_edges_groupbyZ)

    all_y_face = []
    for z in bottom_edges_groupbyZ:
        # print('-' * 50)
        # print(z)
        z_group_edges = bottom_edges_groupbyZ[z]

        # 按照顺序找到y线和x线
        y_intervals = find_y_edge(z_group_edges)
        x_intervals = find_x_edge(z_group_edges)
        
        # print(y_intervals)
        # print(x_intervals)
    
        start = True
   
        # 邻接的两段     画后一个interval的y平面
        for i in range(len(y_intervals)):

            pre_interval_info = y_intervals[i]
            # 对于起始的y线
            if start:
                y_interval_info = pre_interval_info
                y = y_interval_info['y']
                y_interval = y_interval_info['interval']

                for x_interval_info in x_intervals:
                    x = x_interval_info['x']
                    x_interval = x_interval_info['interval']

                    # 找到任意邻接的一条x线
                    if x_interval[0] == y and y_interval[1] == x or x_interval[0] == y and y_interval[0] == x and y_interval[0] != 0:
                        # 往里均分的逻辑还需要修改
                        # TODO
                        # y_step = get_y_step(x_interval[0], x_interval[1], y_step_range)
                        # print(y_step)
                        y_face_index = np.arange(x_interval[0], x_interval[1] + 1e-5, y_step)
                        for y_cand in y_face_index:
                            y_cands[y_cand] += 1

                        

                        for j, index in enumerate(y_face_index):
                            # y_faces = get_y_face(index, max(z, Z_innerbottom), y_interval[0], y_interval[1], z_step, True if j == 0 else False, Z_innerbottom)
                            y_faces = get_y_face(index, max(z, Z_innerbottom), y_interval[0], y_interval[1], z_step,y_step, y_max, True if j == 0 else False, Z_innerbottom, all_z)
                            all_y_face.extend(y_faces)


            if i != len(y_intervals) - 1:
                next_interval_info = y_intervals[i+1]
                pre_y = pre_interval_info['y']
                next_y = next_interval_info['y']
                pre_interval = pre_interval_info['interval']
                next_interval = next_interval_info['interval']

                if pre_interval[1] == next_interval[0]:
                    start = False
                    # 前一段更靠近中心，后一段就默认往里推一个单位
                    if pre_y < next_y and next_y != 0:
                        # 向内推
                        # TODO
                        # y_face_index = [next_y, next_y + y_step_default]
                        y_face_index = [next_y, next_y + y_step]
                        for y_cand in y_face_index:
                            y_cands[y_cand] += 1


                        for j, index in enumerate(y_face_index):
                            # y_faces = get_y_face(index, max(z, Z_innerbottom), next_interval[0], next_interval[1], z_step, True if j == 0 else False, Z_innerbottom)
                            y_faces = get_y_face(index, max(z, Z_innerbottom), next_interval[0], next_interval[1], z_step,y_step, y_max,True if j == 0 else False, Z_innerbottom, all_z)
                            all_y_face.extend(y_faces)

                    # 后一段更靠近中心， 按照y的差值均分
                    elif pre_y > next_y and next_y != 0:
                        # 向内推
                        # TODO
                        # y_step = get_y_step(next_y, pre_y, y_step_range)
                        # print(y_step)
                        y_face_index = np.arange(next_y, pre_y + 1e-5, y_step)
                        for y_cand in y_face_index:
                            y_cands[y_cand] += 1


                        for j, index in enumerate(y_face_index):
                            # y_faces = get_y_face(index, max(z, Z_innerbottom), next_interval[0], next_interval[1], z_step, True if j == 0 else False, Z_innerbottom)
                            y_faces = get_y_face(index, max(z, Z_innerbottom), next_interval[0], next_interval[1], z_step,y_step, y_max,True if j == 0 else False, Z_innerbottom, all_z)
                            all_y_face.extend(y_faces)

                else:
                    start = True


    print('去重前的面数' + str(len(all_y_face)))
    all_y_face = remove_dupl_face(all_y_face)
    clipped_all_y_face = []

    for face_info in all_y_face:
        x_min, x_max, y, z_bottom, z_top = face_info["bound"]

        clipped_x_min = max(x_min, xstart)
        clipped_x_max = min(x_max, xend)

        # 与选择范围没有交集
        if clipped_x_max <= clipped_x_min + TOL:
            continue

        # 原面已经完全位于选择范围内
        if (
            abs(clipped_x_min - x_min) <= TOL
            and abs(clipped_x_max - x_max) <= TOL
        ):
            clipped_all_y_face.append(face_info)
            continue

        # 对跨越选择边界的面进行裁剪
        clipped_face_info = dict(face_info)
        clipped_face_info["bound"] = [
            clipped_x_min,
            clipped_x_max,
            y,
            z_bottom,
            z_top,
        ]
        clipped_face_info["midpoint"] = [
            (clipped_x_min + clipped_x_max) / 2,
            y,
            (z_bottom + z_top) / 2,
        ]
        clipped_face_info["face"] = make_y_rect_face(
            clipped_x_min,
            clipped_x_max,
            y,
            z_bottom,
            z_top,
        )

        clipped_all_y_face.append(clipped_face_info)

    all_y_face = clipped_all_y_face

    # 只登记真正同时写入 IGS 和 OCX 的最终板件，供末尾的点接触修正使用。
    emitted_y_panels = []

    def record_emitted_y_panel(
        face,
        x_min,
        x_max,
        y,
        z_bottom,
        z_top,
        face_type,
    ):
        emitted_y_panels.append({
            'face': face,
            'bound': [x_min, x_max, y, z_bottom, z_top],
            'type': face_type,
        })

    y_cands[0] = 100

    x_list_json = os.path.join(data_root, 'x_list.json')
    with open(x_list_json, 'r', encoding='utf-8') as f:
        x_list_pairs = json.load(f)

    x_lists = []
    for x_list_pair in x_list_pairs:
        print(x_list_pair)
        x_lists.append(x_list_pair[0])
        x_lists.append(x_list_pair[1])

    x_lists = [
        x
        for x in x_lists
        if xstart <= x <= xend
    ]

    x_lists.extend([xstart, xend])
    x_lists = sorted(set(x_lists))

    shuangcediY_reslist = find_edge_x_by_igs(
        shape_iges_path,
        list(y_cands),
        x_lists,
        900
    )
    shuangcediY_reslist = [
        (
            y,
            max(xmin, xstart),
            min(xmax, xend),
        )
        for y, xmin, xmax in shuangcediY_reslist
        if xmin is not None
        and xmax is not None
        and min(xmax, xend) > max(xmin, xstart)
    ]
    outer_bottom_y_panel = get_outer_bottom_y_panel(
        shuangcediY_reslist,
        y_max,
        y_step,
    )
    outer_bottom_upper_face = find_outer_bottom_upper_face(
        all_y_face,
        outer_bottom_y_panel,
        Z_innerbottom,
    )
    merged_outer_bottom_y_panel = None
    print("outer bottom Y panel", outer_bottom_y_panel)
    print(
        "outer bottom upper face",
        outer_bottom_upper_face['bound'] if outer_bottom_upper_face else None,
    )
    print('去重后的面数' + str(len(all_y_face)))

# ------------------------------------------------------------------开始输出------------------------------------------------------------------------------



    stiff_K = 3
    # ocx_path = r'tmp.3docx'
    ocxtree = ET.parse(ocx_path)  # 替换为你的文件名
    ocxxml = ocxtree.getroot()  # 获取根节点
    # start_id = reserve_start_id(ocxxml, START_ID_BASE, context=ocx_path)


    vessels = ocxxml.findall("ocx:Vessel", NS)
    vessel = vessels[0]


    # 容器--->坐标系
    cs = vessel.findall("ocx:CoordinateSystem", NS)[0]
    # 参考面
    frametables = cs.findall("ocx:FrameTables", NS)[0]
    xrefplanes = frametables.findall("ocx:XRefPlanes", NS)[0]
    yrefplanes = frametables.findall("ocx:YRefPlanes", NS)[0]
    zrefplanes = frametables.findall("ocx:ZRefPlanes", NS)[0]

    # 初始化空字典
    # ref_dict = {}

    # 遍历 X、Y、Z 三个 RefPlanes 容器
    for container in [xrefplanes, yrefplanes, zrefplanes]:
        # 找出所有的 <ocx:RefPlane> 子节点
        for refplane in container.findall("ocx:RefPlane", NS):
            name = refplane.get('name')
            id_ = refplane.get('id')
            if name and id_:
                ref_dict[name] = id_

    # 挑选一些面111111111111111111111111111111111111111111111111111
    filtered_y_face = []
    alltype = set()
    random.shuffle(all_y_face)
    for face_info in all_y_face:
        [x_min, x_max, y,  z_bottom, z_top] = face_info['bound']
        if x_min >= 247500.0 and x_max <= 270512.0:
            if face_info['type'] not in alltype:
                alltype.add(face_info['type'])
                filtered_y_face.append(face_info)


    # all_y_face = filtered_y_face
    # print(len(all_y_face))
    igszquery = make_igs_z_query(shape_iges_path)

    # 831
    def hull_bottom_z(x, y):
        hits = igszquery(x, y)
        return min(hits) if hits else None

    # 把水密的Y平面直接加入
    for face_info in all_y_face:
        # if face_info['type'] == 'outnonwatertight':
        if "non" not in face_info['type']:
            # 添加OCX panel
            [x_min, x_max, y,  z_bottom, z_top] = face_info['bound']

            if (
                merged_outer_bottom_y_panel is None
                and face_info is outer_bottom_upper_face
            ):
                bottom_y, bottom_xmin, bottom_xmax = outer_bottom_y_panel
                merged_z_bottom = get_lowest_z_on_y_panel(
                    igszquery,
                    bottom_xmin,
                    bottom_xmax,
                    bottom_y,
                )
                print(
                    "merge outer bottom Y panel",
                    y,
                    x_min,
                    x_max,
                    merged_z_bottom,
                    z_top,
                )
                lower_stiff_zs = get_lower_panel_stiff_zs(
                    bottom_y,
                    y_start,
                    lt_spacings_list_1_3,
                    lt_spacings_list_1_4,
                    lt_spacings_list_2_5,
                )
                if y != y_start and not lower_stiff_zs:
                    raise RuntimeError(
                        "Cannot position merged Y opening without a lower stiffener."
                    )

                merged_result = make_sectioned_y_face_result(
                    shape_iges_path,
                    x_min,
                    x_max,
                    y,
                    z_top,
                )
                if merged_result is None:
                    merged_face = make_y_rect_face(
                        x_min,
                        x_max,
                        y,
                        merged_z_bottom,
                        z_top,
                    )
                else:
                    merged_face = merged_result["face"]
                merged_opening_cells = []
                if y != y_start:
                    merged_face, merged_opening_cells = (
                        add_merged_y_panel_igs_openings(
                            merged_result,
                            merged_face,
                            x_min,
                            x_max,
                            y,
                            z_bottom,
                            bottom_xlist,
                            lower_stiff_zs[0],
                            hull_bottom_z,
                        )
                    )
                builder.Add(compound, merged_face)
                panel, out_idlist = create_panel(
                    vessel,
                    frametables,
                    x_min,
                    x_max,
                    y,
                    merged_z_bottom,
                    z_top,
                    'Girder',#　ｔｏｄｏ
                    keep_zbottom=False,
                    shellline=True,
                    face_info=face_info
                )
                add_outer_bottom_contour(
                    panel,
                    data_root,
                    shape_iges_path,
                    y,
                    x_min,
                    x_max,
                    Z_innerbottom,
                )

                add_merged_panel_stiffeners(
                    panel,
                    out_idlist,
                    compound,
                    builder,
                    merged_result,
                    x_min,
                    x_max,
                    y,
                    merged_z_bottom,
                    z_bottom,
                    z_top,
                    stiff_K,
                    lower_stiff_zs,
                )
                append_y_panel_ocx_openings(
                    panel,
                    merged_opening_cells,
                    y,
                    xrefplanes,
                    zrefplanes,
                )
                append_merged_y_panel_seam(
                    panel,
                    x_min,
                    x_max,
                    y,
                    z_bottom,
                )

                record_emitted_y_panel(
                    merged_face,
                    x_min,
                    x_max,
                    y,
                    merged_z_bottom,
                    z_top,
                    face_info['type'],
                )

                merged_outer_bottom_y_panel = outer_bottom_y_panel
                continue

            builder.Add(compound, face_info['face'])
            print('非水密')
            panel, out_idlist = create_panel(vessel, frametables, x_min, x_max, y,  z_bottom, z_top, 'LongitudinalBulkhead', face_info=face_info)


            # 布置筋材
            dz = (z_top - z_bottom) / stiff_K  # 每一份的高度


            # 舷侧区域  纵骨间距2
            # print('dz')
            # print(dz)
            
            for i in range(1, stiff_K):  # 从 1 到 K-1，生成 K-1 条筋

                z = z_bottom + i * dz
                # 创建筋材边
                edge = BRepBuilderAPI_MakeEdge(gp_Pnt(x_min, y, z), gp_Pnt(x_max, y, z)).Edge()
                # 添加到组合体
                builder.Add(compound, edge)

                ref_info = [[out_idlist[-2], z - z_bottom]]

                add_StiffenedBy(panel,
                                [x_min / 1000.0, y / 1000.0, z / 1000.0],
                                [x_max / 1000.0, y / 1000.0, z / 1000.0],
                                ref_info)

            record_emitted_y_panel(
                face_info['face'],
                x_min,
                x_max,
                y,
                z_bottom,
                z_top,
                face_info['type'],
            )
                
    # writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # writer.AddShape(compound)
    # writer.Write("y_faces.igs")

    

    shape = read_iges_shape(shape_iges_path)

    zbot_sec_pairs = defaultdict()
    # 收集所有的z_bottom和对应的线型交线
    for face_info in all_y_face:
        # if 'non' in face_info['type']:
        [x_min, x_max, y,  z_bottom, z_top] = face_info['bound']
        if z_bottom not in zbot_sec_pairs:
            section_edges = section_shape_by_z(shape, z_bottom)
            zbot_sec_pairs[z_bottom] = section_edges
    

    rib_position_list = bottom_xlist
    top_rib_switch_z = 22565.0

    def get_rib_positions_for_y_face(z_bottom, z_top):
        if top_xlist and z_top > top_rib_switch_z + 1e-3:
            return top_xlist
        return bottom_xlist


    # 双层底高度
    # Z_innerbottom = 2300
    # 内底板以上的Y面
    for face_info in all_y_face:
        if 'non' in face_info['type']:
            # print(face_info['type'])
            [x_min, x_max, y, z_bottom, z_top] = face_info['bound']

            # 获取对应高度的线型截线

            # print('-' * 50)
            # print('z_bottom:' + str(z_bottom))
            # print('y:' + str(y))
            
            section_edges = zbot_sec_pairs[z_bottom]
            pts = find_intersections(section_edges, y)

            x_list = [pt[0] for pt in pts]

            if len(pts) > 1:
                x_range = sorted(set(round(pt[0], 3) for pt in pts))
            else:
                x_range = [0] + sorted(set(round(pt[0], 3) for pt in pts))

            # print(x_range)

            if z_bottom >= Z_innerbottom:
                rib_positions = get_rib_positions_for_y_face(z_bottom, z_top)
                rib_position_inrange = [rib_position for rib_position in rib_positions if rib_position > x_min and rib_position < x_max]
                faces_split = split_y_face_by_ribs(face_info['face'], x_min, x_max, rib_position_inrange)
                # print(faces_split)


                # 非水密    横舱壁内
                # TODO 判断船艏   船艉
                if x_min <= 160000:
                    bulkheadY = faces_split[-1]
                    subx_min, subx_max = bulkheadY[1]
                    faces_split = faces_split[:-1]


                    # TODO
                    if subx_min > x_range[0] and subx_max < x_range[-1]:
                    # if True:

                        # 添加OCX panel
                        print('前半段  横舱壁内')
                        panel, out_idlist = create_panel(vessel, frametables, subx_min, subx_max, y,  z_bottom, z_top, 'LongitudinalBulkhead',face_info=face_info)



                        # 横舱壁内不开孔情况
                        builder.Add(compound, bulkheadY[0])

                        # 布置筋材
                        dz = (z_top - z_bottom) / stiff_K  
                        
                        for i in range(1, stiff_K):  # 从 1 到 K-1，生成 K-1 条筋

                            z = z_bottom + i * dz
                            # 创建筋材边
                            edge = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_min, y, z), gp_Pnt(subx_max, y, z)).Edge()
                            # 添加到组合体
                            builder.Add(compound, edge)

                            ref_info = [[out_idlist[-2], z - z_bottom]]

                            add_StiffenedBy(panel,
                                            [subx_min / 1000.0, y / 1000.0, z / 1000.0],
                                            [subx_max / 1000.0, y / 1000.0, z / 1000.0],
                                            ref_info)

                        record_emitted_y_panel(
                            bulkheadY[0],
                            subx_min,
                            subx_max,
                            y,
                            z_bottom,
                            z_top,
                            face_info['type'],
                        )

                else:
                    bulkheadY = faces_split[0]
                    subx_min, subx_max = bulkheadY[1]


                    faces_split = faces_split[1:]

                    z1 = z_bottom + (z_top - z_bottom) / 3
                    z2 = z_bottom + 2 * (z_top - z_bottom) / 3

                    d = 150

                    # 添加OCX panel


                    # TODO
                    if subx_min >= x_range[0] and subx_max <= x_range[-1]:

                        print('后半段  横舱壁内')
                        panel, out_idlist = create_panel(vessel, frametables, subx_min, subx_max, y,  z_bottom, z_top, 'LongitudinalBulkhead',face_info=face_info)



                        # 横舱壁内不开孔情况
                        builder.Add(compound, bulkheadY[0])

                        # 布置筋材
                        dz = (z_top - z_bottom) / stiff_K  
                        
                        for i in range(1, stiff_K):  # 从 1 到 K-1，生成 K-1 条筋

                            z = z_bottom + i * dz
                            # 创建筋材边
                            edge = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_min, y, z), gp_Pnt(subx_max, y, z)).Edge()
                            # 添加到组合体
                            builder.Add(compound, edge)

                            ref_info = [[out_idlist[-2], z - z_bottom]]

                            add_StiffenedBy(panel,
                                            [subx_min / 1000.0, y / 1000.0, z / 1000.0],
                                            [subx_max / 1000.0, y / 1000.0, z / 1000.0],
                                            ref_info)

                        record_emitted_y_panel(
                            bulkheadY[0],
                            subx_min,
                            subx_max,
                            y,
                            z_bottom,
                            z_top,
                            face_info['type'],
                        )
                

                # 非水密     非横舱壁 当前版本
                if not faces_split:
                    continue

                tag = True
                if faces_split[0][1][-1] <= 160000:
                    faces_split.reverse()
                    tag = False

                outer_bottom_merge_item = None
                if (
                    merged_outer_bottom_y_panel is None
                    and face_info is outer_bottom_upper_face
                ):
                    outer_bottom_merge_item = find_outer_bottom_split_item(
                        faces_split,
                        outer_bottom_y_panel,
                    )

                # 831
                X_ADJ_TOL = 1e-3
                B4_GAP1 = 35.0  # 必须与现有 make_B4_L2_ERES(..., gap1=35.0) 一致
                force_b4_index = None
                drop_original_b4_index = None
                segment_meta = {}
                first_b4_index = None
                scan_valid = True

                # 保持现有 break 语义：只处理实际会遇到的第一个 B4。
                for candidate_i, candidate in enumerate(faces_split):
                    cmin, cmax = candidate[1]
                    hmin = hull_bottom_z(cmin, y)
                    hmax = hull_bottom_z(cmax, y)
                    if hmin is None or hmax is None:
                        # 保持原输出阶段直接取 [0] 的语义；未知时不做迁移。
                        scan_valid = False
                        break

                    candidate_z1 = z_bottom + (z_top - z_bottom) / 3
                    candidate_is_b3 = (
                        candidate_z1 - max(hmin, hmax) >= 1000
                    )
                    segment_meta[candidate_i] = {
                        'is_b3': candidate_is_b3,
                        'low_hull_z': hmax if tag else hmin,
                    }
                    if not candidate_is_b3:
                        first_b4_index = candidate_i
                        break

                if scan_valid and first_b4_index is not None:
                    current_meta = segment_meta[first_b4_index]
                    cur_xmin, cur_xmax = faces_split[first_b4_index][1]
                    low_x = cur_xmax if tag else cur_xmin
                    valid_xrange = (
                        len(pts) > 1
                        and len(x_range) >= 2
                        and x_range[-1] - x_range[0] > X_ADJ_TOL
                    )
                    x_overhang = valid_xrange and (
                        low_x < x_range[0] - X_ADJ_TOL
                        or low_x > x_range[-1] + X_ADJ_TOL
                    )
                    z_overhang = (
                        current_meta['low_hull_z'] is not None
                        and current_meta['low_hull_z']
                            > z_bottom + B4_GAP1 + TOL
                    )
                    b4_overhang = x_overhang or z_overhang
                    if b4_overhang:
                        # 只有确认越壳，才删除原 B4。
                        drop_original_b4_index = first_b4_index
                        if first_b4_index > 0:
                            previous_meta = segment_meta.get(first_b4_index - 1)
                            prev_xmin, prev_xmax = faces_split[first_b4_index - 1][1]
                            shared = abs(
                                (prev_xmax if tag else prev_xmin)
                                - (cur_xmin if tag else cur_xmax)
                            ) <= X_ADJ_TOL
                            if (
                                shared
                                and previous_meta is not None
                                and previous_meta['is_b3'] is True
                            ):
                                force_b4_index = first_b4_index - 1

                for i, item in enumerate(faces_split):

                    # 831
                    if (
                        drop_original_b4_index is not None
                        and i >= drop_original_b4_index
                    ):
                        break


                    z1 = z_bottom + (z_top - z_bottom) / 3
                    z2 = z_bottom + 2 * (z_top - z_bottom) / 3

                    d = 150
                        
                    subx_min, subx_max = item[1]
                    

                    # if subx_min > x_range[0] and subx_max < x_range[-1]:
                    if True:
                        if item is outer_bottom_merge_item:
                            bottom_y, bottom_xmin, bottom_xmax = outer_bottom_y_panel
                            merged_z_bottom = get_lowest_z_on_y_panel(
                                igszquery,
                                bottom_xmin,
                                bottom_xmax,
                                bottom_y,
                            )
                            print(
                                "merge outer bottom Y panel",
                                y,
                                subx_min,
                                subx_max,
                                merged_z_bottom,
                                z_top,
                            )
                            lower_stiff_zs = get_lower_panel_stiff_zs(
                                bottom_y,
                                y_start,
                                lt_spacings_list_1_3,
                                lt_spacings_list_1_4,
                                lt_spacings_list_2_5,
                            )
                            if y != y_start and not lower_stiff_zs:
                                raise RuntimeError(
                                    "Cannot position merged Y opening without a lower stiffener."
                                )

                            merged_result = make_sectioned_y_face_result(
                                shape_iges_path,
                                subx_min,
                                subx_max,
                                y,
                                z_top,
                            )
                            if merged_result is None:
                                merged_face = make_y_rect_face(
                                    subx_min,
                                    subx_max,
                                    y,
                                    merged_z_bottom,
                                    z_top,
                                )
                            else:
                                merged_face = merged_result["face"]
                            merged_opening_cells = []
                            if y != y_start:
                                merged_face, merged_opening_cells = (
                                    add_merged_y_panel_igs_openings(
                                        merged_result,
                                        merged_face,
                                        subx_min,
                                        subx_max,
                                        y,
                                        z_bottom,
                                        bottom_xlist,
                                        lower_stiff_zs[0],
                                        hull_bottom_z,
                                    )
                                )
                            builder.Add(compound, merged_face)
                            panel, out_idlist = create_panel(
                                vessel,
                                frametables,
                                subx_min,
                                subx_max,
                                y,
                                merged_z_bottom,
                                z_top,
                                'Girder',# todo
                                keep_zbottom=False,
                                shellline=True,
                                face_info=face_info
                            )
                            add_outer_bottom_contour(
                                panel,
                                data_root,
                                shape_iges_path,
                                y,
                                subx_min,
                                subx_max,
                                Z_innerbottom,
                            )

                            add_merged_panel_stiffeners(
                                panel,
                                out_idlist,
                                compound,
                                builder,
                                merged_result,
                                subx_min,
                                subx_max,
                                y,
                                merged_z_bottom,
                                z_bottom,
                                z_top,
                                stiff_K,
                                lower_stiff_zs,
                            )
                            append_y_panel_ocx_openings(
                                panel,
                                merged_opening_cells,
                                y,
                                xrefplanes,
                                zrefplanes,
                            )
                            append_merged_y_panel_seam(
                                panel,
                                subx_min,
                                subx_max,
                                y,
                                z_bottom,
                            )

                            record_emitted_y_panel(
                                merged_face,
                                subx_min,
                                subx_max,
                                y,
                                merged_z_bottom,
                                z_top,
                                face_info['type'],
                            )

                            merged_outer_bottom_y_panel = outer_bottom_y_panel
                            continue

                        print(subx_min, subx_max)
                        print(y)
                        tmpz1 = igszquery(subx_min, y)[0]
                        tmpz2 = igszquery(subx_max, y)[0]
                        larger_z = max(tmpz1, tmpz2)
                        print(z1, larger_z)

                        # if z1 - larger_z >= 1000:
                        if (
                            i != force_b4_index
                            and z1 - larger_z >= 1000
                        ):
                            panel, out_idlist = create_panel(vessel, frametables, subx_min, subx_max, y,  z_bottom, z_top, 'LongitudinalBulkhead', keep_zbottom=False,face_info=face_info)

                            # 布置筋材
                            dz = (z_top - z_bottom) / stiff_K  # 每一份的高度

                            for i in range(1, stiff_K):  # 从 1 到 K-1，生成 K-1 条筋

                                z = z_bottom + i * dz
                                # 创建筋材边
                                edge = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_min, y, z), gp_Pnt(subx_max, y, z)).Edge()
                                # 添加到组合体
                                builder.Add(compound, edge)

                                ref_info = [[out_idlist[-2], z - z_bottom]]

                                add_StiffenedBy(panel,
                                                [subx_min / 1000.0, y / 1000.0, z / 1000.0],
                                                [subx_max / 1000.0, y / 1000.0, z / 1000.0],
                                                ref_info)
                                

                            delta_z = dz * (stiff_K - 1)


                            new_face, edges_info = make_B3_L1_ERER_new(y, subx_min, subx_max, z_top,d1 = delta_z + 50)

                            # 添加面 和模板
                            builder.Add(compound, new_face)
                            
                            add_Y_template(panel, edges_info)
                            record_emitted_y_panel(
                                new_face,
                                subx_min,
                                subx_max,
                                y,
                                z_bottom,
                                z_top,
                                face_info['type'],
                            )
                        else:
                            if tag == False:
                                edge1 = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_max, y, z1), gp_Pnt(subx_min, y, z_top-d)).Edge()

                                append = (subx_max - subx_min) * d / (2 * (z_top - z_bottom) / 3)

                                edge2 = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_max, y, z2), gp_Pnt((subx_min + subx_max - append) / 2, y, z_top)).Edge()
                            else:
                                edge1 = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_min, y, z1), gp_Pnt(subx_max, y, z_top-d)).Edge()

                                append = (subx_max - subx_min) * d / (2 * (z_top - z_bottom) / 3)

                                edge2 = BRepBuilderAPI_MakeEdge(gp_Pnt(subx_min, y, z2), gp_Pnt((subx_min + subx_max + append) / 2, y, z_top)).Edge()

                            new_face,  edges_info = make_B4_L2_ERES(y, subx_min, subx_max, z_top, z_bottom, 
                                                        d1=50.0, d2=150.0, 
                                                        e1=2 * (z_top - z_bottom) / 3, e2=500, e3=d,
                                                        r1=800.0, r2=400.0,
                                                        angle1=30.0, gap1=35.0,
                                                        tag=tag)
                        
                            # 添加面 和模板
                            builder.Add(compound, new_face)

                            print('后半段  down 非水密')
                            panel, out_idlist = create_panel(vessel, frametables, subx_min, subx_max, y,  z_bottom, z_top, 'LongitudinalBulkhead',keep_zbottom=False,face_info=face_info)

                            builder.Add(compound, edge1)
                            builder.Add(compound, edge2)
                            
                            # TODO
                            # 斜筋
                            if tag == False:
                                # TODO
                                # 斜筋
                                ref_info = [[out_idlist[-2], z1 - z_bottom, out_idlist[1], 0], [out_idlist[-1], d, out_idlist[0], 0]]
                                last_stiffener_id =  add_StiffenedBy(panel, [subx_max/ 1000.0, y/ 1000.0, z1/ 1000.0], [subx_min/ 1000.0, y/ 1000.0, (z_top-d)/ 1000.0], ref_info)

                                ref_info = [[out_idlist[-2], z2 - z_bottom, out_idlist[1], 0], [out_idlist[0], (subx_min + subx_max + append) / 2 - subx_min, out_idlist[-1], 0]]
                                add_StiffenedBy(panel, [subx_max/ 1000.0, y/ 1000.0, z2/ 1000.0], [((subx_min + subx_max + append) / 2)/ 1000.0, y/ 1000.0,  z_top/ 1000.0], ref_info)

                                add_Y_template(panel, edges_info, last_stiffener_id)
                            else:
                                # TODO
                                # 斜筋
                                ref_info = [[out_idlist[-2], z1 - z_bottom, out_idlist[0], 0], [out_idlist[-1], d, out_idlist[1], 0]]
                                last_stiffener_id =  add_StiffenedBy(panel, [subx_min/ 1000.0, y/ 1000.0, z1/ 1000.0], [subx_max/ 1000.0, y/ 1000.0, (z_top-d)/ 1000.0], ref_info)

                                ref_info = [[out_idlist[-2], z2 - z_bottom, out_idlist[0], 0], [out_idlist[0], (subx_min + subx_max + append) / 2 - subx_min, out_idlist[-1], 0]]
                                add_StiffenedBy(panel, [subx_min/ 1000.0, y/ 1000.0, z2/ 1000.0], [((subx_min + subx_max + append) / 2)/ 1000.0, y/ 1000.0,  z_top/ 1000.0], ref_info)

                                add_Y_template(panel, edges_info, last_stiffener_id)

                            record_emitted_y_panel(
                                new_face,
                                subx_min,
                                subx_max,
                                y,
                                z_bottom,
                                z_top,
                                face_info['type'],
                            )
                                

                            break
                        

    point_connection_patches = [
        build_rect_y_face_info(
            patch_x_min,
            patch_x_max,
            patch_y,
            patch_z_bottom,
            patch_z_top,
            'point_connection_patch',
        )
        for (
            patch_x_min,
            patch_x_max,
            patch_y,
            patch_z_bottom,
            patch_z_top,
        ) in find_point_connection_patch_bounds(
            emitted_y_panels,
            bottom_ribs=bottom_xlist,
            top_ribs=top_xlist,
            x_min_limit=xstart,
            x_max_limit=xend,
        )
    ]
    print('point connection patches', len(point_connection_patches))

    # 点接触补板独立输出，不再参与候选板去重或 B3/B4 模板判断。
    for patch_info in point_connection_patches:
        patch_x_min, patch_x_max, patch_y, patch_z_bottom, patch_z_top = (
            patch_info['bound']
        )
        if not is_point_connection_patch_inside_hull(
            patch_info['bound'],
            hull_bottom_z,
        ):
            print('skip point connection patch outside hull', patch_info['bound'])
            continue

        builder.Add(compound, patch_info['face'])
        panel, out_idlist = create_panel(
            vessel,
            frametables,
            patch_x_min,
            patch_x_max,
            patch_y,
            patch_z_bottom,
            patch_z_top,
            'LongitudinalBulkhead',
            face_info=face_info
        )

        patch_dz = (patch_z_top - patch_z_bottom) / stiff_K
        for stiff_index in range(1, stiff_K):
            stiff_z = patch_z_bottom + stiff_index * patch_dz
            stiff_edge = BRepBuilderAPI_MakeEdge(
                gp_Pnt(patch_x_min, patch_y, stiff_z),
                gp_Pnt(patch_x_max, patch_y, stiff_z),
            ).Edge()
            builder.Add(compound, stiff_edge)
            add_StiffenedBy(
                panel,
                [patch_x_min / 1000.0, patch_y / 1000.0, stiff_z / 1000.0],
                [patch_x_max / 1000.0, patch_y / 1000.0, stiff_z / 1000.0],
                [[out_idlist[-2], stiff_z - patch_z_bottom]],
            )
        print('add point connection patch', patch_info['bound'])

    # TODO   内底板高度需要手动设置
    
    x_min = 77700
    # print(y_cands)
    # s = sorted(list(y_cands))
    # print(s)
    shape = read_iges_shape(shape_iges_path)

    print(shuangcediY_reslist)
    generated_lowestY_reslist = []
    for (y, xmin, xmax) in shuangcediY_reslist:
        if y <= y_max - y_step:    
            if merged_outer_bottom_y_panel is not None:
                merged_y, merged_xmin, merged_xmax = merged_outer_bottom_y_panel
                if (
                    abs(y - merged_y) <= 1e-3
                    and abs(xmin - merged_xmin) <= 1e-3
                    and abs(xmax - merged_xmax) <= 1e-3
                ):
                    ref_panel, _ = create_panel(
                        vessel,
                        frametables,
                        xmin,
                        xmax,
                        y,
                        0,
                        Z_innerbottom,
                        'Girder',
                        keep_zbottom=True,
                        shellline=True,
                        face_info=face_info
                    )
                    vessel.remove(ref_panel)
                    continue

            print('-' * 50)
            print(y, xmin, xmax) 
            _compound, results = make_y_plane_faces_from_igs(
                shape_iges_path,
                [(y, xmin, xmax)],
                z_max=Z_innerbottom,
            )

            print(results)
            # builder.Add(compound, _compound)

            panel, out_idlist = create_panel(vessel, frametables, xmin, xmax, y,  0, Z_innerbottom, 'Girder', keep_zbottom=False, shellline=True,face_info=face_info)

            OC = ET.SubElement(panel, "ocx:OuterContour")
            
            # TODO
            params = SectionParams(
                input_geometry = shape_iges_path,
                axis = 'y',
                value = y,

                ymin = None,
                ymax = None,

                zmin=-1000,
                zmax=Z_innerbottom,
                
                xmin=xmin,
                xmax=xmax,

                input_unit="mm",
                output_unit="Um",

                samples=500,

                fit_tol=1e-7,
                min_curve_length=1e-2,
                duplicate_tol=1e-3,
                overlap_tol=1e-3,
                connection_tol=1e-2,
                endpoint_tol=1e-3,
                boundary_tol=1e-10,
                recursive_clip_depth=50,

                export_iges=True,
                export_iges_path=f"section_curves_y{y}.igs",
                output_xml="debug_output.xml",
            )

            extract_section_curves(params, OC)


            dighole = True
            z_list = []
            opening_cells = []


            if y == y_start:
                spacing_list = lt_spacings_list_1_3
                dighole = False
            elif y == 0:
                spacing_list = lt_spacings_list_2_5
            else:
                spacing_list = lt_spacings_list_1_4

            curz = 0 
            for i, spacing in enumerate(spacing_list):
                if i != len(spacing_list) - 1:
                    curz += spacing
                    z_list.append(curz)
            
            print(z_list)
            if dighole:
                if not z_list:
                    raise RuntimeError(
                        "Cannot position Y opening without a lower stiffener."
                    )
                opening_cells = get_lower_y_panel_opening_cells(
                    xmin,
                    xmax,
                    y,
                    Z_innerbottom,
                    rib_position_list,
                    z_list[0],
                )
            #　print(xmin, xmax)
            print(results[0]["error"])
            successful_opening_cells = add_y_panel_igs_openings(
                results[0],
                opening_cells,
            )

            builder.Add(compound, results[0]["face"])

            lines = add_z_lines_to_y_plane_result(
                results[0],
                z_list,
                compound,
            )


            print(lines)
            for stiff in lines:
                p1 = [stiff['start'][0] / 1000.0, y / 1000.0, stiff['start'][2] / 1000.0]
                p2 = [stiff['end'][0] / 1000.0, y / 1000.0, stiff['end'][2] / 1000.0]

                ref_info = [[out_idlist[-1], (Z_innerbottom - stiff['z'])]]
                add_StiffenedBy(panel, p1, p2, ref_info)

            append_y_panel_ocx_openings(
                panel,
                successful_opening_cells,
                y,
                xrefplanes,
                zrefplanes,
            )

            generated_lowestY_reslist.append((y, xmin, xmax))
            


    print(y_max)

    longitudinal_grider_reslist = list(generated_lowestY_reslist)

    if merged_outer_bottom_y_panel is not None:
        longitudinal_grider_reslist.append(
            merged_outer_bottom_y_panel
        )

    output_bottom_xlist = [
        x for x in bottom_xlist
        if xstart <= x <= xend
    ]
    if not water_tank_iges_path:
        raise ValueError("缺少水舱 IGES 路径 water_tank_iges_path")
    wbt_x_list = find_overlapping_yz_plane_x_values(water_tank_iges_path)
    forbidden_x_boundaries = {
    "type": "watertight_transverse_bulkhead",
    "values": [
        x for x in wbt_x_list
        if xstart <= x <= xend
    ]
}
    export_longitudinal_y_rules(
        lowestY_reslist=longitudinal_grider_reslist,
        y_stiff_list=(
            y_stiff_list
            if y_stiff_list is not None
            else [y for y in y_cands if y != 0]
        ),
        shape_iges_path=shape_iges_path,
        x_candidates=x_lists,
        find_edge_x_by_igs_func=find_edge_x_by_igs,
        output_x_list=output_bottom_xlist,
        forbidden_x_boundaries_list=forbidden_x_boundaries,
        fourth_deck_z_mm=z_second,
    )


    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(compound)
    writer.Write(output_igs_path)


    
    # assert_unique_nplcid_ids(ocxxml, context=output_path)
    _expand_ocx_qnames(ocxxml)
    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_path, encoding="utf-8", xml_declaration=True)



# if __name__ == '__main__':

#     json_path = "dk2_sections.json"
#     shape_iges_path = "shape.igs"
#     output_path = 'ocx_with_Y.3docx'
#     ocx_path = r'tmp.3docx'

#     generate_y(json_path, shape_iges_path, output_path, ocx_path)

# 5195

# [327525.0, 20370.0, 24012.5]
# 312975.0, 20370.0, 21117.5


if __name__ == '__main__':
    params = {'Z_innerbottom': 2380, 'lt_nums_1_3': 3, 'lt_spacing_1_3': 793, 'lt_spacings_list_1_3': [793, 793, 793], 'lt_nums_1_4': 3, 'lt_spacing_1_4': 793, 'lt_spacings_list_1_4': [793, 793, 793], 'lt_nums_2_4': 3, 'lt_spacing_2_4': 793, 'lt_spacings_list_2_4': [793, 793, 793], 'lt_nums_2_5': 3, 'lt_spacing_2_5': 793, 'lt_spacings_list_2_5': [793, 793, 793], 'y_step': 2520, 'z_step': 2895, 'y_start': 2730, 'bottom_xlist': [176000.0, 176533.0, 177066.0, 177600.0, 179550.0, 183750.0, 187950.0, 192150.0, 194100.0, 198300.0, 202500.0, 206700.0, 208650.0, 212850.0, 217050.0, 221250.0, 223600.0, 227800.0, 232000.0, 236200.0, 238300.0, 241366.0, 244432.0, 247500.0, 249450.0, 253650.0, 257850.0, 262050.0, 264000.0, 268200.0, 272400.0, 276600.0, 278550.0, 282750.0, 286950.0, 291150.0, 293100.0, 294713.0, 296326.0, 297939.1], 'top_xlist': [176800.0, 179550.0, 185850.0, 194100.0, 200400.0, 208650.0, 214950.0, 223600.0, 229900.0, 238300.0, 242900.0, 249450.0, 255750.0, 264000.0, 270300.0, 278550.0, 284850.0, 293100.0, 295519.0]}
    generate_y(**params)








