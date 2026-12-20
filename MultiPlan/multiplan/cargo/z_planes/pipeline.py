import os
import sys
from pathlib import Path



from multiplan.cargo.z_planes.z_sections import make_z_shape
from multiplan.cargo.z_planes.z_faces import make_face
from multiplan.cargo.z_planes.z_template import make_ztemplate
from multiplan.cargo.z_planes.template_fix import build_planes
from multiplan.cargo.z_planes.face_extend import rebuild_all
# from finez import refine
from multiplan.cargo.z_planes.stiffeners import refine_z_face

import json

def run_pipeline(
        data_root,
        y_stiff_list,
        y_max,
        bottom_xlist, top_xlist,
        pt_2,pt_3,
        x_list, 
        y_list,
        start,
        end,
        shape,
        water_tank_iges_path=None,
        reference_iges_path=None,
):
    if water_tank_iges_path is None:
        water_tank_iges_path = reference_iges_path
    if not water_tank_iges_path:
        raise ValueError("缺少水舱 IGES 路径 water_tank_iges_path")
    if (x_list is None) != (y_list is None):
        raise ValueError("x_list 和 y_list 必须同时提供")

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


    print("STEP1: 生成粗z平面轮廓")

    make_z_shape(
        os.path.join(data_root, "stepinfo/dk2_sections.json"),
        os.path.join(data_root, shape),
        os.path.join(data_root,"1_z_section_faces.igs"),
        bottom_list,
        top_list,
        y_max,
        pt_2,
        pt_3,
        start,
        end
    )

    print("STEP2: 构建粗z平面")

    make_face(
        os.path.join(data_root,"1_z_section_faces.igs"),
        os.path.join(data_root,"2_clean_faces.igs")
    )

    print("STEP3: 生成细z模板轮廓线并写入ocx")

    make_ztemplate(
        os.path.join(data_root, "stepinfo/dk2_sections.json"),
        os.path.join(data_root,"3_try_to_z_template.igs"),
        os.path.join(data_root,'tmp.3docx'),
        os.path.join(data_root,'ocx_with_Z.3docx'),
        bottom_list,
        top_list,
        pt_2,
        pt_3,
        y_max,
        start,
        end,
        shape
    )

    print("STEP4: 修正轮廓线")

    build_planes(
        os.path.join(data_root,"3_try_to_z_template.igs"),
        os.path.join(data_root,"2_clean_faces.igs"),
        os.path.join(data_root,"4_z_plane.igs")
    )

    print("STEP5: 构建细Z平面（非主甲板）")

    rebuild_all(
        os.path.join(data_root,"2_clean_faces.igs"),
        os.path.join(data_root,"4_z_plane.igs"),
        os.path.join(data_root,"5_refined_z_faces.igs")
    )

    print("STEP6: 在细z平面结构上布筋")

    # # refine(
    # #     "2_clean_faces.igs",
    # #     "5_refined_z_faces.igs",
    # #     "6_finez.igs",
    # #     "ocx_with_Z.3docx",
    # #     "ocx_with_Z_with_stiffenerd.3docx"
    # # )

    refine_z_face(os.path.join(data_root,"5_refined_z_faces.igs"),
                  os.path.join(data_root,"6_finez.igs"), 
                  os.path.join(data_root,"output_with_edges.igs"), 
                  os.path.join(data_root,"ocx_with_Z.3docx"), 
                  os.path.join(data_root,"ocx_with_Z_with_stiffenerd.3docx"),
                  y_stiff_list,
                  x_list=x_list,
                  y_list=y_list,
                  shape_iges_path=shape if os.path.isabs(shape) or os.path.dirname(shape) else os.path.join(data_root, shape),
                  reference_iges_path=water_tank_iges_path,
                  # 回退候选包括强框和横舱壁档位
                  frame_x_list=list(bottom_list) + list(top_list))

    print("最终输出：5_refined_z_faces.igs, ocx_with_Z_withs_stiffener.3docx")

if __name__ == "__main__":

    run_pipeline()
