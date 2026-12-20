import os
import sys
from pathlib import Path


# from generate_stepinfov2.turn import build_json_list_1
from multiplan.cargo.x_frames.transverse_bulkhead import make_hengcangbi
from multiplan.cargo.x_frames.hull_edges import get_edge
from multiplan.cargo.x_frames.frame_faces import extract_face
from multiplan.cargo.x_frames.bottom_clip import clip_bottom
from multiplan.cargo.x_frames.section_cut import cut_face_top
from multiplan.cargo.x_frames.mirror import process_iges
from multiplan.cargo.x_frames.bulkhead_stiffeners import refine_x
from multiplan.cargo.x_frames.bulkhead_stiffeners_clipped import refine_x as refine_xv2
from multiplan.cargo.x_frames.step_outline import main
from multiplan.cargo.x_frames.quad_sections import generate_sections
import json


def run_pipeline(
        data_root,
        y_max,
        platform_4,
        cangkouwei_z,
        z_panel_list, 
        z_stiff_list,
        y_panel_list, 
        y_stiff_list,

        bottom_xlist, top_xlist,
        water_tank_iges_path=None,
        ):

    print("STEP1: 生成强框结构台阶轮廓")

   
    # with open(os.path.join(data_root, "FR_info.json"), 'r', encoding='utf-8') as f:
    #     bottom_fr = json.load(f)
    # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    # with open(os.path.join(data_root, "FR_info_top.json"), 'r', encoding='utf-8') as f:
    #     top_fr = json.load(f)
    # print(f"📌 Loaded {len(top_fr)} top_fr")

    # bottom_list = []   # 经过多方案数据处理计算后得出的数据，将来与多方案生成关联
    # top_list = []
    # for fr in bottom_fr:
    #     bottom_list.append(fr.get("X_sum"))
    # for fr in top_fr:
    #     top_list.append(fr.get("X_sum"))

    bottom_list = bottom_xlist
    top_list = top_xlist

    
    bottom_list.sort()
    top_list.sort()
    # 需要最外侧y值


    result = []
    for i in range(len(bottom_list)-1):
        a = bottom_list[i]
        b = bottom_list[i+1]
        if (b-a)>3000:
            mid = (a+b)/2
            result.append(mid)
    generate_sections(
        result,
        y_panel_list[1],
        z_panel_list[1],
        os.path.join(data_root, "shape_3.igs"),
        os.path.join(data_root, "quad_sections.igs"),
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X_add.3docx")
    )

    main(
        y_max,
        bottom_list,
        os.path.join(data_root, "stepinfo/dk2_sections.json"),
        os.path.join(data_root, "2_step_bottom.igs")
    )
    main(
        y_max,
        top_list,
        os.path.join(data_root, "stepinfo/dk2_sections.json"),
        os.path.join(data_root, "2_step_top.igs")
    )
    print("STEP2: 获取强框结构与船壳相交的近似外轮廓线")

    get_edge(
        os.path.join(data_root, "shape_3.igs"),
        # [os.path.join(data_root, "FR_info.json"),os.path.join(data_root, "FR_info_top.json")],
        bottom_list,
        top_list,
        [os.path.join(data_root, "3_edges_bottom.igs"),os.path.join(data_root, "3_edges_top.igs")]
    )

    print("STEP4: 构建未切割的顶部和底部强框结构")

    extract_face(
        [os.path.join(data_root, "3_edges_top.igs"), os.path.join(data_root, "3_edges_bottom.igs")],
        [os.path.join(data_root, "2_step_top.igs"), os.path.join(data_root, "2_step_bottom.igs")],
        [os.path.join(data_root, "4_x_step_top.igs"), os.path.join(data_root, "4_x_step_bottom.igs")]
    )

    print("STEP5: 切割顶部和底部强框结构(并输出对应ocx)")

    clip_bottom(
        [os.path.join(data_root, "4_x_step_top.igs"), os.path.join(data_root, "4_x_step_bottom.igs")],
        [os.path.join(data_root, "5_x_fr_top.igs"), os.path.join(data_root, "5_x_fr_bottom.igs")],
        platform_4,  # 四平台高度
        [True, False],
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X_bottom.3docx"),
        water_tank_iges_path=water_tank_iges_path,
    )

    cut_face_top(
        os.path.join(data_root, "5_x_fr_top.igs"),
        os.path.join(data_root, "7_refined_maindeck.igs"),  #　ｚ平面生成之后调用
        os.path.join(data_root, "6_x_fr_top.igs"),
        platform_4,  # 四平台高度
        cangkouwei_z, #　舱口围高度
        False,
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X_top.3docx"),
        water_tank_iges_path=water_tank_iges_path,
    )

    print("STEP6: 生成水密横舱壁并写入ocx")

    process_iges(
        os.path.join(data_root, "2_step_bottom.igs"),
        os.path.join(data_root, "7_mirror_bottom.igs"),
        cangkouwei_z # 舱口围高度
    )

    make_hengcangbi(
        os.path.join(data_root, "7_mirror_bottom.igs"),
        os.path.join(data_root, "stepinfo/dk2_sections.json"),
        os.path.join(data_root, "hengcangbi.igs"),
        os.path.join(data_root, "hengcangbi_1.igs"),
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "ocx_with_X.3docx"),
        cangkouwei_z,
        platform_4,
        z_panel_list,
        y_panel_list,
        water_tank_iges_path=water_tank_iges_path,
    )

    print("STEP7: 生成水密横舱壁布筋并写入ocx")
    #　外部输入的布筋ｌｉｓｔ
    refine_x(
        os.path.join(data_root, "hengcangbi_1.igs"),
        os.path.join(data_root, "refined_hengcangbi.igs"),
        os.path.join(data_root, "refined_hengcangbi.igs"),
        os.path.join(data_root, "ocx_with_X.3docx"),
        os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        z_panel_list, 
        z_stiff_list,
        y_panel_list, 
        y_stiff_list,
        platform_4
    )
    refine_xv2(
        os.path.join(data_root, "hengcangbi.igs"),
        os.path.join(data_root, "refined_hengcangbi_1.igs"),
        os.path.join(data_root, "refined_hengcangbi_1.igs"),
        os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        z_panel_list, 
        z_stiff_list,
        y_panel_list, 
        y_stiff_list,
        platform_4
    )

    print("最终输出：hengcangbi.igs, 5_x_fr_bottom.igs, 6_x_fr_top.igs, ocx_with_X.3docx, ocx_with_X_bottom.3docx, ocx_with_X_top.3docx")

# if __name__ == "__main__":

#     run_pipeline()
