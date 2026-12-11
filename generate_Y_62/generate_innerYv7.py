#单舱段测试优化问题50

from collections import defaultdict
import json
import os

from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESControl import IGESControl_Writer
import xml.etree.ElementTree as ET
try:
    from .longitudinal_rules_export import (
        export_innerY_longitudinal_z_rules,
        make_panel_z_rule,
        merge_innerY_z_rules_into_longitudinal,
    )
except ImportError:
    from longitudinal_rules_export import (
        export_innerY_longitudinal_z_rules,
        make_panel_z_rule,
        merge_innerY_z_rules_into_longitudinal,
    )


start_id = 70000
ref_dict = {}

# Optional manual override for local inner-Y generation.
# Keep both values as None to use the range from data/x_list.json.
# INNER_Y_TEST_X_MIN = 148500
# INNER_Y_TEST_X_MAX = 206700

GEOM_TOL = 1e-6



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


def _points_equal(point1, point2, tol=GEOM_TOL):
    return (
        abs(float(point1[0]) - float(point2[0])) <= tol
        and abs(float(point1[1]) - float(point2[1])) <= tol
    )


def _append_outline_edge(edges, start, end, tol=GEOM_TOL):
    start = (float(start[0]), float(start[1]))
    end = (float(end[0]), float(end[1]))

    if _points_equal(start, end, tol):
        return

    if edges and not _points_equal(edges[-1][1], start, tol):
        raise ValueError(
            "Inner-Y outline is discontinuous: "
            f"previous end={edges[-1][1]}, next start={start}"
        )

    edges.append((start, end))


def build_local_inner_y_levels(z_cands, get_bound, x_min, x_max):
    """Resolve the active left/right boundary for every Z interval."""
    if x_min >= x_max:
        raise ValueError(
            f"Invalid Inner-Y X range: x_min={x_min}, x_max={x_max}"
        )
    if len(z_cands) < 2:
        raise ValueError(
            "Inner-Y requires at least two Z levels to build a closed outline"
        )

    levels = []
    current_left = float(x_min)
    current_right = float(x_max)

    for index in range(len(z_cands) - 1):
        z_top = float(z_cands[index])
        z_bottom = float(z_cands[index + 1])
        raw_left, raw_right = get_bound(z_top)

        left_event = None
        right_event = None

        if raw_left is not None:
            effective_left = max(float(raw_left), float(x_min))
            if abs(effective_left - current_left) > GEOM_TOL:
                left_event = effective_left
            current_left = effective_left

        if raw_right is not None:
            effective_right = min(float(raw_right), float(x_max))
            if abs(effective_right - current_right) > GEOM_TOL:
                right_event = effective_right
            current_right = effective_right

        if current_left >= current_right - GEOM_TOL:
            crossed_left_limit = (
                raw_left is not None
                and float(raw_left) >= float(x_max) - GEOM_TOL
            )
            crossed_right_limit = (
                raw_right is not None
                and float(raw_right) <= float(x_min) + GEOM_TOL
            )

            # A local Inner-Y can naturally disappear when the original
            # stepped outline crosses the requested X limit. In that case
            # the last valid interval must close at this z_top; carrying its
            # boundary down creates the hanging tail below the real profile.
            if levels and (crossed_left_limit or crossed_right_limit):
                probe_left = current_left
                probe_right = current_right
                reentry = None

                # The generated panel is one connected face. Do not silently
                # discard a lower interval if the clipped profile reappears.
                for probe_index in range(index + 1, len(z_cands) - 1):
                    probe_z = float(z_cands[probe_index])
                    probe_raw_left, probe_raw_right = get_bound(probe_z)

                    if probe_raw_left is not None:
                        probe_left = max(
                            float(probe_raw_left), float(x_min)
                        )
                    if probe_raw_right is not None:
                        probe_right = min(
                            float(probe_raw_right), float(x_max)
                        )

                    if probe_left < probe_right - GEOM_TOL:
                        reentry = {
                            "z": probe_z,
                            "left": probe_left,
                            "right": probe_right,
                            "raw_bound": [
                                probe_raw_left,
                                probe_raw_right,
                            ],
                        }
                        break

                if reentry is not None:
                    raise ValueError(
                        "Inner-Y clipped profile becomes disconnected: "
                        f"it terminates at z={z_top} but becomes valid "
                        f"again at {reentry}"
                    )

                print(
                    "Inner-Y clipped profile terminates at Z:",
                    z_top,
                    "local_bound:",
                    [current_left, current_right],
                    "raw_bound:",
                    [raw_left, raw_right],
                )
                break

            raise ValueError(
                "Inner-Y has no valid width after applying local X range: "
                f"z={z_top}, left={current_left}, right={current_right}, "
                f"requested=[{x_min}, {x_max}], "
                f"raw_bound={[raw_left, raw_right]}"
            )

        levels.append(
            {
                "index": index,
                "z_top": z_top,
                "z_bottom": z_bottom,
                "left": current_left,
                "right": current_right,
                "left_event": left_event,
                "right_event": right_event,
                "raw_bound": [raw_left, raw_right],
            }
        )

    if not levels:
        raise ValueError(
            "Inner-Y has no valid intervals inside the requested X range: "
            f"[{x_min}, {x_max}]"
        )

    return levels


def build_inner_y_outline(levels, x_min, x_max):
    """Build an ordered, closed, stepped X-Z outline from local level data."""
    if not levels:
        raise ValueError("Inner-Y local boundary table is empty")

    edges = []
    top_z = levels[0]["z_top"]

    # Top boundary: left to right.
    _append_outline_edge(edges, (x_min, top_z), (x_max, top_z))

    # Right boundary: top to bottom, including horizontal step changes.
    previous_right = float(x_max)
    for level in levels:
        z_top = level["z_top"]
        z_bottom = level["z_bottom"]
        right = level["right"]

        _append_outline_edge(
            edges, (previous_right, z_top), (right, z_top)
        )
        _append_outline_edge(edges, (right, z_top), (right, z_bottom))
        previous_right = right

    # Bottom boundary: right to left.
    bottom_z = levels[-1]["z_bottom"]
    bottom_left = levels[-1]["left"]
    _append_outline_edge(
        edges, (previous_right, bottom_z), (bottom_left, bottom_z)
    )

    # Left boundary: bottom to top, including horizontal step changes.
    current_left = bottom_left
    for index in range(len(levels) - 1, -1, -1):
        level = levels[index]
        z_top = level["z_top"]
        previous_left = (
            float(x_min) if index == 0 else levels[index - 1]["left"]
        )

        _append_outline_edge(
            edges, (current_left, level["z_bottom"]), (current_left, z_top)
        )
        _append_outline_edge(
            edges, (current_left, z_top), (previous_left, z_top)
        )
        current_left = previous_left

    if not _points_equal(edges[-1][1], edges[0][0]):
        _append_outline_edge(edges, edges[-1][1], edges[0][0])

    validate_inner_y_outline(edges, x_min, x_max)
    return edges


def validate_inner_y_outline(edges, x_min, x_max):
    if len(edges) < 4:
        raise ValueError(
            f"Inner-Y outline has too few valid edges: {len(edges)}"
        )

    for index, edge in enumerate(edges):
        start, end = edge

        if _points_equal(start, end):
            raise ValueError(
                f"Inner-Y outline contains a zero-length edge at index {index}: "
                f"{edge}"
            )

        if (
            start[0] < x_min - GEOM_TOL
            or start[0] > x_max + GEOM_TOL
            or end[0] < x_min - GEOM_TOL
            or end[0] > x_max + GEOM_TOL
        ):
            raise ValueError(
                f"Inner-Y outline edge is outside requested X range at "
                f"index {index}: edge={edge}, range=[{x_min}, {x_max}]"
            )

        is_horizontal = abs(start[1] - end[1]) <= GEOM_TOL
        is_vertical = abs(start[0] - end[0]) <= GEOM_TOL
        if not is_horizontal and not is_vertical:
            raise ValueError(
                f"Inner-Y outline contains a non-orthogonal edge at "
                f"index {index}: {edge}"
            )

        next_start = edges[(index + 1) % len(edges)][0]
        if not _points_equal(end, next_start):
            raise ValueError(
                f"Inner-Y outline is not continuous at edge {index}: "
                f"end={end}, next_start={next_start}"
            )

    points = [edge[0] for edge in edges]
    twice_area = 0.0
    for index, point in enumerate(points):
        next_point = points[(index + 1) % len(points)]
        twice_area += (
            point[0] * next_point[1] - next_point[0] * point[1]
        )

    if abs(twice_area) <= GEOM_TOL:
        raise ValueError("Inner-Y outline has zero enclosed area")


def build_inner_y_bottom_chain(edges, x_min, x_max):
    """Return the free stepped boundary; X-limit sides stay as OCX GridRefs."""
    bottom_chain = []

    for start, end in edges[1:]:
        is_vertical_x_limit = (
            abs(start[0] - end[0]) <= GEOM_TOL
            and (
                abs(start[0] - x_min) <= GEOM_TOL
                or abs(start[0] - x_max) <= GEOM_TOL
            )
        )
        if is_vertical_x_limit:
            continue

        bottom_chain.append([list(start), list(end)])

    if not bottom_chain:
        raise ValueError(
            "Inner-Y OCX bottom_chain is empty after local range processing"
        )

    for index in range(len(bottom_chain) - 1):
        if not _points_equal(
            bottom_chain[index][1],
            bottom_chain[index + 1][0],
        ):
            raise ValueError(
                "Inner-Y OCX bottom_chain is discontinuous after removing "
                f"X-limit sides: segment {index} ends at "
                f"{bottom_chain[index][1]}, next starts at "
                f"{bottom_chain[index + 1][0]}"
            )

    return bottom_chain


def validate_inner_y_stiffeners(stiffeners, levels, x_min, x_max):
    for index, stiffener in enumerate(stiffeners):
        start, end = stiffener[0], stiffener[1]
        z_value = float(start[1])
        start_x = float(start[0])
        end_x = float(end[0])

        if abs(z_value - float(end[1])) > GEOM_TOL:
            raise ValueError(
                f"Inner-Y stiffener {index} is not horizontal: {stiffener}"
            )
        if start_x >= end_x - GEOM_TOL:
            raise ValueError(
                f"Inner-Y stiffener {index} has no valid length: {stiffener}"
            )
        if (
            start_x < x_min - GEOM_TOL
            or end_x > x_max + GEOM_TOL
        ):
            raise ValueError(
                f"Inner-Y stiffener {index} exceeds requested X range: "
                f"{stiffener}, range=[{x_min}, {x_max}]"
            )

        matching_levels = [
            level
            for level in levels
            if (
                level["z_bottom"] - GEOM_TOL
                <= z_value
                <= level["z_top"] + GEOM_TOL
            )
        ]
        if not matching_levels:
            raise ValueError(
                f"Inner-Y stiffener {index} is outside the Z profile: "
                f"{stiffener}"
            )

        if not any(
            start_x >= level["left"] - GEOM_TOL
            and end_x <= level["right"] + GEOM_TOL
            for level in matching_levels
        ):
            raise ValueError(
                f"Inner-Y stiffener {index} exceeds the local stepped outline: "
                f"{stiffener}"
            )


def make_inner_y_face(edges, y_value):
    wire_builder = BRepBuilderAPI_MakeWire()

    for index, ((x1, z1), (x2, z2)) in enumerate(edges):
        edge_builder = BRepBuilderAPI_MakeEdge(
            gp_Pnt(x1, y_value, z1),
            gp_Pnt(x2, y_value, z2),
        )
        if not edge_builder.IsDone():
            raise RuntimeError(
                f"OpenCascade failed to build Inner-Y edge {index}: "
                f"{((x1, z1), (x2, z2))}"
            )
        wire_builder.Add(edge_builder.Edge())

    if not wire_builder.IsDone():
        raise RuntimeError(
            "OpenCascade failed to build the closed Inner-Y wire"
        )

    wire = wire_builder.Wire()
    plane = gp_Pln(gp_Pnt(0, y_value, 0), gp_Dir(0, 1, 0))
    face_builder = BRepBuilderAPI_MakeFace(plane, wire, True)
    if not face_builder.IsDone():
        raise RuntimeError(
            "OpenCascade failed to build the Inner-Y face from the local outline"
        )

    face = face_builder.Face()
    if not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError(
            "OpenCascade built an invalid Inner-Y face; output was not written"
        )

    return face


def add_inner_y_iges_line(writer, start, end, y_value, label):
    edge_builder = BRepBuilderAPI_MakeEdge(
        gp_Pnt(start[0], y_value, start[1]),
        gp_Pnt(end[0], y_value, end[1]),
    )
    if not edge_builder.IsDone():
        raise RuntimeError(
            f"OpenCascade failed to build Inner-Y {label}: "
            f"start={start}, end={end}"
        )
    writer.AddShape(edge_builder.Edge())

def create_panel(vessel, frametables, x_min, x_max, y,  z_bottom, z_top, type = 'LongitudinalBulkhead', keep_zbottom = True, bottom_chain = None):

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
                                "ocx:tightness": 'watertight'})
    start_id += 1

    ET.SubElement(panel, "Description").text = 'LongitudinalBulkhead'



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
        # LimitedBy 仅保留 FreeEdgeCurve3D：不再写入 X 边界 GridRef（2026-11-12）
        ET.SubElement(limited, "ocx:GridRef", 
                        attrib={"refid": Xrefid,
                        "ocx:refType": "ocx:GridRef"
                        })
        out_idlist.append(Xrefid)

    out_idlist.append(Yrefid)

    zcands = [z_bottom, z_top] if keep_zbottom else [z_top]
    for z in zcands:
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
        # LimitedBy 仅保留 FreeEdgeCurve3D：不再写入 Z 边界 GridRef（2026-11-12）
        ET.SubElement(limited, "ocx:GridRef", 
                            attrib={"refid": Zrefid,
                            "ocx:refType": "ocx:GridRef"
                            })
        out_idlist.append(Zrefid)

    if keep_zbottom == False and bottom_chain is not None:
        edges = ET.SubElement(limited, "ocx:FreeEdgeCurve3D", attrib={'id': "nplcid" + str(start_id), 'name': "Y"})
        start_id += 1
        CompositeCurve3D = ET.SubElement(edges, "ocx:CompositeCurve3D", attrib={'id': "nplcid" + str(start_id)})
        start_id += 1
        for seg in bottom_chain:
            if seg[0][0] == seg[1][0]:
                newx = float(seg[0][0]) / 1000.0
                refname = 'X' + str(newx)
                print(refname)
                if refname in ref_dict:
                    refid = ref_dict[refname]
                else:
                    refid = 'nplcid'+str(start_id)
                    start_id += 1
                    plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                        attrib={"id": refid, "name": refname})
                    ref_dict[refname] = refid
                    ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newx),"unit":"Um"})
            else:
                newz = float(seg[0][1]) / 1000.0
                refname = 'Z' + str(newz)
                print(refname)
                if refname in ref_dict:
                    refid = ref_dict[refname]
                else:
                    refid = 'nplcid'+str(start_id)
                    start_id += 1
                    plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                                        attrib={"id": refid, "name": refname})
                    ref_dict[refname] = refid
                    ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newz),"unit":"Um"})

            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id), "refid": refid, 'parameter': '0'})
            
            expand3Dpoint(line, 'StartPoint', [seg[0][0] / 1000.0, y / 1000.0, seg[0][1] / 1000.0])
            expand3Dpoint(line, 'EndPoint', [seg[1][0] / 1000.0, y / 1000.0, seg[1][1] / 1000.0]) 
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

def generate_innerY(
    # 主甲板高度
    maindeck_z,
    # 四平台高度
    pf4_z,
    # 三平台高度
    pf3_z,
    # 二平台高度
    pf2_z,

    # 二平台以下布筋
    lt2_3_4_list =  [
        965,
        965,
        965
    ],

    # 二平台以上布筋
    lt2_4_3_list =  [
        965,
        965,
        965
    ],
    lt21_4_3_list = [
        1447,
        1447
    ],
    lt22_4_3 = 1845,

    bottom_xlist = None,
    top_xlist = None,
    test_x_min = None,
    test_x_max = None,
    xstart = None,
    xend = None
):
    global start_id

    # Every run reparses tmp.3docx, so cached reference IDs from a failed or
    # previous run must not be reused against the new XML tree.
    ref_dict.clear()


    data_root = 'data'



    ocx_path = os.path.join(data_root, 'tmp.3docx')
    ocxtree = ET.parse(ocx_path)  # 替换为你的文件名
    ocxxml = ocxtree.getroot()  # 获取根节点
    _expand_ocx_qnames(ocxxml)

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




    x_list_json = os.path.join(data_root, 'x_list.json')
    with open(x_list_json, 'r', encoding='utf-8') as f:
        x_list = json.load(f)

    if not x_list or not x_list[0] or not x_list[-1]:
        raise ValueError("data/x_list.json is empty; cannot generate Inner-Y")

    source_x_min = float(x_list[0][0])
    source_x_max = float(x_list[-1][-1])

    requested_x_min = (
        test_x_min
        if test_x_min is not None
        else xstart
    )
    requested_x_max = (
        test_x_max
        if test_x_max is not None
        else xend
    )

    x_min = (
        source_x_min
        if requested_x_min is None
        else float(requested_x_min)
    )
    x_max = (
        source_x_max
        if requested_x_max is None
        else float(requested_x_max)
    )

    if x_min < source_x_min - GEOM_TOL or x_max > source_x_max + GEOM_TOL:
        raise ValueError(
            "Inner-Y requested X range is outside data/x_list.json: "
            f"requested=[{x_min}, {x_max}], "
            f"x_list=[{source_x_min}, {source_x_max}]"
        )
    if x_min >= x_max:
        raise ValueError(
            f"Inner-Y requested X range is invalid: [{x_min}, {x_max}]"
        )

    leftx = x_min
    rightx = x_max
    print(
        "Inner-Y X range:",
        [leftx, rightx],
        "source:",
        [source_x_min, source_x_max],
    )


    json1 = os.path.join(data_root, 'stepinfo/steps_result.json')

    # TODO
    stepinfo_json = os.path.join(data_root, 'stepinfo/dk2_sections.json')
    # stepinfo_json = r'C:\Users\weichang\Desktop\多方案GUI_v7\dk2_sections.json'
    # stepinfo_json = r'C:\Users\weichang\Desktop\多方案GUI_v7\H2873\dk2_sections_2873.json'


    y_max = get_max_y(json1)

    with open(stepinfo_json, 'r', encoding='utf-8') as f:
        stepinfo = json.load(f)

    z_cands = set()
    for group in stepinfo:
        sections = group['sections']
        for sec in sections:
            if sec["z"] >= pf4_z:
                z_cands.add(sec["z"])
                
    # z_cands.add(maindeck_z - lt22_4_3)
    z_cands.add(maindeck_z)
    z_cands = list(z_cands)
    z_cands.sort()
    z_cands.reverse()

    print(z_cands)
    

    def get_bound(z):
        leftbound = None
        rightbound = None

        for group in stepinfo:
            sections = group['sections']
            for sec in sections:
                
                if abs(float(sec['z']) - float(z)) <= GEOM_TOL:
                    # print(sec)
                    if leftbound == None and sec['y2'] == None:
                        # print(sec)
                        leftbound = group['yz_x'][1]
                    elif rightbound == None and sec['y1'] == None:
                        rightbound = group['yz_x'][0]
                
        return [leftbound, rightbound]


    # 右侧向下
    # 右侧向左
    # 左侧向上(逆序)
    # 左侧向左（逆序）


    required_z_levels = {
        "pf2_z": pf2_z,
        "pf3_z": pf3_z,
        "pf4_z": pf4_z,
    }
    missing_z_levels = [
        name
        for name, value in required_z_levels.items()
        if value not in z_cands
    ]
    if missing_z_levels:
        raise ValueError(
            "Inner-Y stiffener generation is missing required Z levels: "
            f"{missing_z_levels}; z_cands={z_cands}"
        )

    pf2_idx = z_cands.index(pf2_z)
    pf3_idx = z_cands.index(pf3_z)
    pf4_idx = z_cands.index(pf4_z)

    local_levels = build_local_inner_y_levels(
        z_cands,
        get_bound,
        leftx,
        rightx,
    )

    if bottom_xlist is None or top_xlist is None:
        raise ValueError(
            "Inner-Y requires both bottom_xlist and top_xlist for stiffeners"
        )

    bottom_list = sorted(
        {
            float(x)
            for x in bottom_xlist
            if leftx - GEOM_TOL <= float(x) <= rightx + GEOM_TOL
        }
    )
    top_list = sorted(
        {
            float(x)
            for x in top_xlist
            if leftx - GEOM_TOL <= float(x) <= rightx + GEOM_TOL
        }
    )


    writer = IGESControl_Writer()


    all_stiffs = []
    profile_top_z = float(local_levels[0]["z_top"])
    profile_bottom_z = float(local_levels[-1]["z_bottom"])
    all_required_null_panel_zs = [maindeck_z, pf2_z, pf3_z, pf4_z]
    required_null_panel_zs = [
        panel_z
        for panel_z in all_required_null_panel_zs
        if (
            profile_bottom_z - GEOM_TOL
            <= float(panel_z)
            <= profile_top_z + GEOM_TOL
        )
    ]
    skipped_null_panel_zs = [
        panel_z
        for panel_z in all_required_null_panel_zs
        if panel_z not in required_null_panel_zs
    ]
    if skipped_null_panel_zs:
        print(
            "Inner-Y skips panel rules outside clipped Z profile:",
            skipped_null_panel_zs,
            "profile:",
            [profile_bottom_z, profile_top_z],
        )
    innerY_panel_rules = [
        make_panel_z_rule(panel_z, None, [], None, None)
        for panel_z in required_null_panel_zs
    ]


    for level in local_levels:
        i = level["index"]
        curz = level["z_top"]
        nextz = level["z_bottom"]
        bounds = [level["left_event"], level["right_event"]]
        x_min = level["left"]
        x_max = level["right"]

        print(curz, nextz, bounds)
        is_required_null_panel = any(
            abs(float(curz) - float(panel_z)) <= GEOM_TOL
            for panel_z in required_null_panel_zs
        )
        if not is_required_null_panel:
            innerY_panel_rules.append(
                make_panel_z_rule(
                    curz, nextz, bounds, x_min, x_max, index=i + 1
                )
            )


        data_root = 'data'

        # # TODO
        # with open(os.path.join(data_root, "FR_info.json"), 'r', encoding='utf-8') as f:
        #     bottom_fr = json.load(f)
        # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
        # with open(os.path.join(data_root, "FR_info_top.json"), 'r', encoding='utf-8') as f:
        #     top_fr = json.load(f)
        # print(f"📌 Loaded {len(top_fr)} top_fr")

        # with open(r"C:\Users\weichang\Desktop\多方案GUI_v7\H2873\FR_info.json", 'r', encoding='utf-8') as f:
        #     bottom_fr = json.load(f)
        # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
        # with open(r"C:\Users\weichang\Desktop\多方案GUI_v7\H2873\FR_info_top.json", 'r', encoding='utf-8') as f:
        #     top_fr = json.load(f)
        # print(f"📌 Loaded {len(top_fr)} top_fr")

        # bottom_list = []
        # top_list = []
        # for fr in bottom_fr:
        #     bottom_list.append(fr.get("X_sum"))
        # for fr in top_fr:
        #     top_list.append(fr.get("X_sum"))


        newz = float(curz) / 1000.0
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

        # 绘制Z平面所在位置的    筋
        if i not in [0, pf2_idx, pf3_idx, pf4_idx]:
            if i < pf2_idx:
                x_list = top_list
            else:
                x_list = bottom_list

            leftend = x_min
            if bounds[0] != None:
                for candidate_x in x_list:
                    if candidate_x > leftend + GEOM_TOL:
                        leftend = candidate_x
                        break

            rightend = x_max
            if bounds[1] != None:
                for candidate_x in reversed(x_list):
                    if candidate_x < rightend - GEOM_TOL:
                        rightend = candidate_x
                        break

            if leftend >= rightend - GEOM_TOL:
                raise ValueError(
                    "Inner-Y platform stiffener has no valid length: "
                    f"z={curz}, left={leftend}, right={rightend}, "
                    f"local_bound={[x_min, x_max]}"
                )

            tmpstiff = [[leftend, curz],[rightend, curz], [Zrefid, 0]]
            all_stiffs.append(tmpstiff)
            


            add_inner_y_iges_line(
                writer,
                (leftend, curz),
                (rightend, curz),
                y_max,
                "platform stiffener",
            )

            

        # 绘制Z平面之间的    筋
        print(curz, i, pf2_idx)
        if i != 0:
            if pf2_idx - i == 2:
                space_list = lt21_4_3_list
            elif pf2_idx - i == 1:
                space_list = lt2_4_3_list
            else:
                space_list = lt2_3_4_list

            print(i, space_list)
            base_z = curz
            z_list = []
            for spacing in space_list[:-1]:
                curz -= spacing
                z_list.append(curz)


            for z in z_list:

                if x_min >= x_max - GEOM_TOL:
                    raise ValueError(
                        "Inner-Y intermediate stiffener has no valid length: "
                        f"z={z}, local_bound={[x_min, x_max]}"
                    )

                tmpstiff = [[x_min, z],[x_max, z], [Zrefid, abs(z - base_z)]]
                all_stiffs.append(tmpstiff)

                add_inner_y_iges_line(
                    writer,
                    (x_min, z),
                    (x_max, z),
                    y_max,
                    "intermediate stiffener",
                )



    

    # # 右侧向下
    # part1_edges = []
    # # 右侧向左
    # part2_edges = []
    # # 左侧向上(逆序)
    # part3_edges = []
    # # 左侧向左（逆序）
    # part4_edges = []


    # Replace the legacy partially assembled edges with one ordered local outline.
    all_edges = build_inner_y_outline(local_levels, leftx, rightx)
    bottom_chain = build_inner_y_bottom_chain(
        all_edges, leftx, rightx
    )
    print("Inner-Y local levels:", local_levels)
    print("Inner-Y OCX bottom_chain:", bottom_chain)
    print("Inner-Y closed outline:", all_edges)

    validate_inner_y_stiffeners(
        all_stiffs, local_levels, leftx, rightx
    )

    # OCC validation happens before rule export and OCX output.
    face = make_inner_y_face(all_edges, y_max)

    export_innerY_longitudinal_z_rules(innerY_panel_rules, all_stiffs, y_max)
    merge_innerY_z_rules_into_longitudinal()

    panel, _ = create_panel(vessel, frametables, leftx, rightx, y_max, None, maindeck_z, keep_zbottom=False, bottom_chain=bottom_chain)


    for stiff in all_stiffs:

        start_p = stiff[0]
        end_p = stiff[1]
        ref_info = [stiff[2]]


        stiffener_id =  add_StiffenedBy(panel,
                                        [start_p[0] / 1000.0, y_max / 1000.0, start_p[1] / 1000.0],
                                        [end_p[0] / 1000.0, y_max / 1000.0, end_p[1] / 1000.0],
                                        ref_info) 


    writer.AddShape(face)
    igs_output_path = os.path.join(data_root, 'newneicangbi.igs')
    write_status = writer.Write(igs_output_path)
    if write_status != IFSelect_RetDone:
        raise RuntimeError(
            f"Failed to write Inner-Y IGES output: {igs_output_path}; "
            f"status={write_status}"
        )


    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    ET.indent(ocxtree, space="  ", level=0)
    output_path = os.path.join(data_root, 'ocx_with_neicangbi.3docx')
    ocxtree.write(output_path, encoding="utf-8", xml_declaration=True)







if __name__ == '__main__':
    generate_innerY(
        # 主甲板高度
        30200,
        # 四平台高度
        5195,
        # 三平台高度
        13880,
        # 二平台高度
        22565,
        bottom_xlist=[77700.0, 81900.0, 86100.0, 90300.0, 92250.0, 96450.0, 100650.0, 104850.0, 106800.0, 111000.0, 115200.0, 119400.0, 121350.0, 125550.0, 129750.0, 133950.0, 135900.0, 140100.0, 144300.0, 148500.0, 150450.0, 154650.0, 158850.0, 163050.0, 165000.0, 169200.0, 173400.0, 177600.0, 179550.0, 183750.0, 187950.0, 192150.0, 194100.0, 198300.0, 202500.0, 206700.0, 208650.0, 212850.0, 217050.0, 221250.0, 223600.0, 227800.0, 232000.0, 236200.0, 238300.0, 241366.0, 244432.0, 247500.0, 249450.0, 253650.0, 257850.0, 262050.0, 264000.0, 268200.0, 272400.0, 276600.0, 278550.0, 282750.0, 286950.0, 291150.0, 293100.0, 297300.0, 301500.0, 305700.0, 307650.0, 311850.0, 316050.0, 320250.0, 322200.0, 326400.0, 330600.0, 334800.0],
        top_xlist=[84000.0, 92250.0, 98550.0, 106800.0, 113100.0, 121350.0, 127650.0, 135900.0, 142200.0, 150450.0, 156750.0, 165000.0, 171300.0, 179550.0, 185850.0, 194100.0, 200400.0, 208650.0, 214950.0, 223600.0, 229900.0, 238300.0, 242900.0, 249450.0, 255750.0, 264000.0, 270300.0, 278550.0, 284850.0, 293100.0, 299400.0, 307650.0, 313950.0, 322200.0, 328500.0]
    )

