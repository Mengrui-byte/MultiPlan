import os
import sys
from pathlib import Path

parent_dir = Path(__file__).resolve().parent
sys.path.insert(0, str(parent_dir))
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCC.Core.TopoDS import topods, TopoDS_Compound
from inner_bottom_edge_copy import (
    generate_and_export,
    generate_inner_bottom_edge,
    load_dk2_sections,
    resolve_fore_step_x,
)
from build_chain_inner_bottom import build_chain_wire, export_iges
from ndb_cut import cut_face, read_iges_file, get_faces_from_shape, extend_wire_to_face_boundaries
from fine_inner import refine_hatch_coaming
from OCC.Core.BRepFeat import BRepFeat_SplitShape
import os
import json


from OCC.Core.BRep import BRep_Tool
from OCC.Core.TopAbs import TopAbs_VERTEX


def select_face_with_zero_y_boundary_endpoint(selected_faces, y_tolerance=1e-6):
    """Return the only face having a boundary endpoint near global Y = 0."""
    if y_tolerance < 0:
        raise ValueError("y_tolerance must be non-negative")

    matching_faces = []
    for face in selected_faces:
        edge_explorer = TopExp_Explorer(face, TopAbs_EDGE)
        face_matches = False

        while edge_explorer.More() and not face_matches:
            edge = topods.Edge(edge_explorer.Current())
            vertex_explorer = TopExp_Explorer(edge, TopAbs_VERTEX)

            while vertex_explorer.More():
                vertex = topods.Vertex(vertex_explorer.Current())
                if abs(BRep_Tool.Pnt(vertex).Y()) <= y_tolerance:
                    matching_faces.append(face)
                    face_matches = True
                    break
                vertex_explorer.Next()

            edge_explorer.Next()

    if len(matching_faces) == 1:
        return matching_faces[0]
    if not matching_faces:
        raise ValueError(
            "No face has a boundary edge endpoint with Y near zero "
            f"(tolerance={y_tolerance})"
        )
    raise ValueError(
        "More than one face has a boundary edge endpoint with Y near zero "
        f"(tolerance={y_tolerance}, matches={len(matching_faces)})"
    )


def run_pipeline(
        data_root,
        bottom_xlist,
        y_panel_list,
        z_min,
        y_stiff_list,
        df_3,
        start,
        end,
        shape_iges_path=None
):

    print("STEP1: 构建内底板切割曲线并写入ocx")
    # with open("FR_info.json", 'r', encoding='utf-8') as f:
    #     bottom_fr = json.load(f)
    # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    with open(os.path.join(data_root, 'x_list.json'), 'r', encoding='utf-8') as f:
        x_lists = json.load(f)

    # bottom_list = []   # 经过多方案数据处理计算后得出的数据，将来与多方案生成关联
    # for fr in bottom_fr:
    #     bottom_list.append(fr.get("X_sum"))
    # bottom_list.sort()
    x_list = bottom_xlist.copy()
    # x_list = bottom_list
    x1_list = bottom_xlist.copy()
    # x_list = [77700, 81900, 86100.0, 90300.0, 96450.0, 100650.0, 104850.0, 111000.0, 115200.0, 119400.0, 125550.0, 129750.0, 133950.0, 140100.0, 144300.0, 148500.0,
    # 154650.0, 158850.0, 163050.0, 169200.0, 173400.0, 179550.0, 183750.0, 187950.0, 194100.0, 198300.0, 202500.0, 208650.0, 212850.0, 217050.0, 223600.0, 227800.0, 232000.0, 238300.0, 241060.0, 244740.0, 249450.0, 252706.0, 255962.0, 259006.0, 264000.0, 267256.0, 270512.0, 273556.0, 278550.0, 281806.0, 285062.0, 288106.0, 293100.0, 296356.0, 299612.0, 302656.0, 305700.0, 307650.0, 310906.0, 314162.0, 317206.0, 320250.0, 322200.0, 325456.0, 328712.0, 331756.0, 334800.0]
    for index, x in enumerate(x_lists):
        if index==0:
            continue
        elif index<len(x_lists)/2:
            print(x[0])
            x_list.remove(x[0])
        else:
            print(x[1])
            x_list.remove(x[1])

    # x_list.remove(92250)
    # x_list.remove(106800)
    # x_list.remove(121350)
    # x_list.remove(135900)
    # x_list.remove(150450)
    # x_list.remove(165000)
    # x_list.remove(177600)
    # x_list.remove(192150)
    # x_list.remove(206700)
    # x_list.remove(221250)
    # x_list.remove(236200)
    # x_list.remove(247500)
    # x_list.remove(262050)
    # x_list.remove(276600)
    # x_list.remove(291150)
    # x_list.remove(305700)
    # x_list.remove(320250)
    # x1_list.remove(90300)
    # x1_list.remove(104850)
    # x1_list.remove(119400)
    # x1_list.remove(133950)
    # x1_list.remove(148500)
    # x1_list.remove(163050)
    # x1_list.remove(179550)
    # x1_list.remove(194100)
    # x1_list.remove(208650)
    # x1_list.remove(223600)
    # x1_list.remove(238300)
    # x1_list.remove(249450)
    # x1_list.remove(264000)
    # x1_list.remove(278550)
    # x1_list.remove(293100)
    # x1_list.remove(307650)
    # x1_list.remove(322200)

    # y_list = [2730.0,5250.0,7770.0,10290.0,12810.0,15330.0,17850.0,20370.0]
    y_panel_list.pop()
    del y_panel_list[0]
    y_list = y_panel_list
    print(y_list)
    input_iges = shape_iges_path or os.path.join(data_root,"shape_3.igs")
    if shape_iges_path and not os.path.isabs(input_iges) and not os.path.dirname(input_iges):
        input_iges = os.path.join(data_root, input_iges)
    output_iges = os.path.join(data_root,"result_path_1000.igs")

    min_dist_required = df_3.iloc[2,1]

    # 船艏收尾纵桁 X：从 dk2_sections 读取（原写死 305700）
    # 此处需要用到全舱段信息文件dk2_sections_1.json，而非可能为部分舱段信息的dk2_sections.json
    dk2_path = os.path.join(data_root, "stepinfo/dk2_sections_1.json")
    dk2_sections = load_dk2_sections(dk2_path)
    fore_step_x = resolve_fore_step_x(dk2_sections, z_min)
    print("[IB] 收尾纵桁 X=%.1f（dk2_sections 中 y=None 的强框位置）" % fore_step_x)

    points = generate_and_export(
        x_list,
        y_list,
        input_iges,
        output_iges,
        z0=z_min,
        min_dist_required=min_dist_required,
        stop_x=fore_step_x
    )
    print(points)

    # import time
    # time.sleep(1000)
    # points = [(77700, 7770.0, 2300.0),(86100, 10290.0, 2300.0),(90300.0, 12810.0, 2300.0),(100650.0, 15330.0, 2300.0),(111000.0, 17850.0, 2300.0),
    #           (119400.0, 20370.0, 2300.0),(217050.0, 20370.0, 2300.0),(232000.0, 17850.0, 2300.0),(244740.0, 15330.0, 2300.0),(259006.0, 12810.0, 2300.0),
    #           (270512.0, 10290.0, 2300.0),(281806.0, 7770.0, 2300.0),(296356.0, 5250.0, 2300.0),(305700.0, 2730.0, 2300.0)]
    #　(77700, 7770.0, 2300.0)
    # (81900, 10290.0, 2300.0)
    # (86100.0, 10290.0, 2300.0)
    # (90300.0, 10290.0, 2300.0)
    # (96450.0, 12810.0, 2300.0)
    # (100650.0, 15330.0, 2300.0)
    # (104850.0, 15330.0, 2300.0)
    # (111000.0, 17850.0, 2300.0)
    # (115200.0, 17850.0, 2300.0)
    # (119400.0, 20370.0, 2300.0)
    # (125550.0, 20370.0, 2300.0)
    # (129750.0, 20370.0, 2300.0)
    # (133950.0, 20370.0, 2300.0)
    # (140100.0, 20370.0, 2300.0)
    # (144300.0, 20370.0, 2300.0)
    # (148500.0, 20370.0, 2300.0)
    # (154650.0, 20370.0, 2300.0)
    # (158850.0, 20370.0, 2300.0)
    # (163050.0, 20370.0, 2300.0)
    # (169200.0, 20370.0, 2300.0)
    # (173400.0, 20370.0, 2300.0)
    # (179550.0, 20370.0, 2300.0)
    # (183750.0, 20370.0, 2300.0)
    # (187950.0, 20370.0, 2300.0)
    # (194100.0, 20370.0, 2300.0)
    # (198300.0, 20370.0, 2300.0)
    # (202500.0, 20370.0, 2300.0)
    # (208650.0, 20370.0, 2300.0)
    # (212850.0, 20370.0, 2300.0)
    # (217050.0, 20370.0, 2300.0)
    # (223600.0, 17850.0, 2300.0)
    # (227800.0, 17850.0, 2300.0)
    # (232000.0, 17850.0, 2300.0)
    # (238300.0, 15330.0, 2300.0)
    # (241060.0, 15330.0, 2300.0)
    # (244740.0, 15330.0, 2300.0)
    # (249450.0, 12810.0, 2300.0)
    # (252706.0, 12810.0, 2300.0)
    # (255962.0, 12810.0, 2300.0)
    # (259006.0, 10290.0, 2300.0)
    # (264000.0, 10290.0, 2300.0)
    # (267256.0, 10290.0, 2300.0)
    # (270512.0, 7770.0, 2300.0)
    # (273556.0, 7770.0, 2300.0)
    # (278550.0, 7770.0, 2300.0)
    # (281806.0, 7770.0, 2300.0)
    # (285062.0, 5250.0, 2300.0)
    # (288106.0, 5250.0, 2300.0)
    # (293100.0, 5250.0, 2300.0)
    # (296356.0, 5250.0, 2300.0)
    # (299612.0, 2730.0, 2300.0)
    # (302656.0, 2730.0, 2300.0)
    # (305700.0, 2730.0, 2300.0)
    # (307650.0, 2730.0, 2300.0)
    # (310906.0, 2730.0, 2300.0)
    # (314162.0, 2730.0, 2300.0)
    # print(bottom_list)
    edges, edge_source_map, Stiffeners = generate_inner_bottom_edge(
        points, bottom_xlist,
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "neidiban.3docx"),
        z_min, start, end, input_iges,
        # 收尾台阶位置：X 已在上面按 dk2_sections 推出并作为扫描终点，
        # Y 由轮廓点推得；这里显式传入，避免函数内部再读一次 dk2。
        fore_step_x=fore_step_x,
        work_dir=data_root,
    )

    # for e in edges:
    #     print(edge_source_map[e])

    chain, wire = build_chain_wire(
        data_root,
        edges,
        edge_source_map,
        x0=start,
        y0=end,
        output_ocx = os.path.join(data_root,"neidiban.3docx"),
        start=start/1000,
        end=end/1000
    )

    export_iges(
        wire,
        os.path.join(data_root,"output_chain.igs")
    )
    face_shape = read_iges_file(os.path.join(data_root,"z_bottom_face.igs"))
    face = get_faces_from_shape(face_shape)
    split = BRepFeat_SplitShape(face[0])
    split.Add(wire, face[0])
    split.Build()
    result_shape = split.Shape()
    exp = TopExp_Explorer(result_shape, TopAbs_FACE)
    selected_faces = []
    while exp.More():
        f = topods.Face(exp.Current())
        selected_faces.append(f)
        exp.Next()
    print(len(selected_faces))
    # wire_cut_extended, edges = extend_wire_to_face_boundaries(wire, face[0])
    # selected_faces = cut_face(wire, face)
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(select_face_with_zero_y_boundary_endpoint(selected_faces))
    #　writer.AddShape(selected_faces[1])
    # for e in chain:
    #     writer.AddShape(e)
    # writer.AddShape(wire)

    writer.Write(os.path.join(data_root,"debug.igs"))
    print("\n✅ 完成，已输出到 debug.igs")
    input_igs = os.path.join(data_root,"debug.igs")
    output_igs = os.path.join(data_root,"output_with_edges.igs")
    output_igs_1 = os.path.join(data_root,"output_with_edges.igs")
    refine_hatch_coaming(input_igs, output_igs, output_igs_1, os.path.join(data_root,"neidiban.3docx"), os.path.join(data_root,"neidiban_with_stiffenerd.3docx"), Stiffeners, y_stiff_list)

    

if __name__ == "__main__":

    run_pipeline()
