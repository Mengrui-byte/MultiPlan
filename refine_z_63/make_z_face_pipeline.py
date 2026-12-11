import os
import sys
from pathlib import Path

parent_dir = Path(__file__).resolve().parent
sys.path.insert(0, str(parent_dir))


from z_with_shape import make_z_shape
from make_z_face import make_face
from make_z_template import make_ztemplate
from ztemplate_fix import build_planes
from expend_allv3 import rebuild_all
# from finez import refine
from fine import refine_z_face

import json

def run_pipeline(
        data_root,
        y_stiff_list,
        y_max,
        bottom_xlist, top_xlist,
        pt_2,
        pt_3,
):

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
        os.path.join(data_root, "shape_2.igs"),
        os.path.join(data_root,"1_z_section_faces.igs"),
        bottom_list,
        top_list,
        y_max,
        pt_2,
        pt_3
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
        y_max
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

    # refine(
    #     "2_clean_faces.igs",
    #     "5_refined_z_faces.igs",
    #     "6_finez.igs",
    #     "ocx_with_Z.3docx",
    #     "ocx_with_Z_with_stiffenerd.3docx"
    # )

    refine_z_face(os.path.join(data_root,"5_refined_z_faces.igs"),
                  os.path.join(data_root,"6_finez.igs"), 
                  os.path.join(data_root,"output_with_edges.igs"), 
                  os.path.join(data_root,"ocx_with_Z.3docx"), 
                  os.path.join(data_root,"ocx_with_Z_with_stiffenerd.3docx"),
                  y_stiff_list)

    print("最终输出：5_refined_z_faces.igs, ocx_with_Z_withs_stiffener.3docx")

if __name__ == "__main__":

    run_pipeline('data',
                [687.0, 1374.0, 2061.0, 2748.0, 3485.0, 4140.0, 4795.0, 6105.0, 6760.0, 7415.0, 8725.0, 9380.0, 10035.0, 11345.0, 12000.0, 12655.0, 13965.0, 14620.0, 15275.0, 16585.0, 17240.0, 17895.0, 19205.0, 19860.0, 20515.0, 21825.0, 22480.0, 23135.0, 24275.0, 25500.0],
                [77700.0, 81900.0, 86100.0, 90300.0, 92250.0, 96450.0, 100650.0, 104850.0, 106800.0, 111000.0, 115200.0, 119400.0, 121350.0, 125550.0, 129750.0, 133950.0, 135900.0, 140100.0, 144300.0, 148500.0, 150450.0, 154650.0, 158850.0, 163050.0, 165000.0, 169200.0, 173400.0, 177600.0, 179550.0, 183750.0, 187950.0, 192150.0, 194100.0, 198300.0, 202500.0, 206700.0, 208650.0, 212850.0, 217050.0, 221250.0, 223600.0, 227800.0, 232000.0, 236200.0, 238300.0, 241366.0, 244432.0, 247500.0, 249450.0, 253650.0, 257850.0, 262050.0, 264000.0, 268200.0, 272400.0, 276600.0, 278550.0, 282750.0, 286950.0, 291150.0, 293100.0, 297300.0, 301500.0, 305700.0, 307650.0, 311850.0, 316050.0, 320250.0, 322200.0, 326400.0, 330600.0, 334800.0],
                [84000.0, 92250.0, 98550.0, 106800.0, 113100.0, 121350.0, 127650.0, 135900.0, 142200.0, 150450.0, 156750.0, 165000.0, 171300.0, 179550.0, 185850.0, 194100.0, 200400.0, 208650.0, 214950.0, 223600.0, 229900.0, 238300.0, 242900.0, 249450.0, 255750.0, 264000.0, 270300.0, 278550.0, 284850.0, 293100.0, 299400.0, 307650.0, 313950.0, 322200.0, 328500.0])
