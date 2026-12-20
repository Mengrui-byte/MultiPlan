import os
import sys
from pathlib import Path

from multiplan.cargo.maindeck.deck_outline import points_to_face_clipped, generate_facepoints, read_parameters_from_excel
from multiplan.cargo.maindeck.rotate_to_xy import rotate_face_to_xy_plane
from multiplan.cargo.maindeck.plane_angle import find_and_compute_plane_angle
from multiplan.cargo.maindeck.templates import dk1_tilt
from OCC.Core.Interface import Interface_Static
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from multiplan.cargo.maindeck.deck_template import extend_edges_pipeline
from multiplan.cargo.maindeck.template_fix import build_planes
from multiplan.cargo.z_planes.face_extend import rebuild_all
from multiplan.cargo.maindeck.tilt_from_xy import tilt_xy_plane_from_igs
from multiplan.cargo.maindeck.stiffeners import refine_maindeck
from multiplan.cargo.geometry.face_boundary import get_face_boundary_xyz
from OCC.Core.IFSelect import IFSelect_RetDone
import multiplan.cargo.maindeck.plane_angle as get_theta
import os

def write_iges(shapes, filename):

    writer = IGESControl_Writer("MM", 1)

    for s in shapes:
        if s != None:
            writer.AddShape(s)

    status = writer.Write(filename)

    if status == IFSelect_RetDone:
        print("IGES written:", filename)
    else:
        print("IGES export failed")


def run_pipeline(
        data_root,
        D,
        Camber_Y,
        Camber_Z,
        W,
        y_max,
        list,
        start,
        end,
        B,
        F_E
):

    # filename = "hatchcoaming_mdeck_parameter.xlsx"
    # try:
    #     params = read_parameters_from_excel(os.path.join(data_root, "hatchcoaming_mdeck_parameter.xlsx"))
    #     print("✅ 成功读取参数：")
    #     for k, v in params.items():
    #         print(f"   {k} = {v}")

    #     B = params['B']
    #     # D = params['D']
    #     # T = params['T']
    #     # Camber_Z = params['Camber Z']
    #     # Camber_Y = params['Camber Y']
    #     # W = params['W']
    #     F_E = params['F.E.']
    #     Xstart = params['Xstart']
    #     Xend = params['Xend']
    #     # Hatch_Y = params['Hatch Y']
    #     # E = params['E']
    #     # St_Y = params['St Y']

    #     print(f"\n🎯 已加载变量")
    # except FileNotFoundError:
    #     print(f"❌ 文件未找到: {filename}")
    # except ValueError as e:
    #     print(f"❌ 数据格式错误: {e}")
    # except Exception as e:
    #     print(f"❌ 其他错误: {e}")
    # B= 51000
    #　F_E = 20
    # Xstart = 169200
    # Xend = 219400

    # y_cut = B/2-W-F_E #23080
    y_cut = B/2-W # 23100
    # print(Xstart, Xend, B/2, Camber_Y, D+Camber_Z, D)
    # import time
    # time.sleep(1000)
    mdeck_points = generate_facepoints(start, end, B/2, Camber_Y, D+Camber_Z, D) #quads
    # print(len(mdeck_points))
    clipped = points_to_face_clipped(mdeck_points, y_cut)
    if clipped is None:
        raise RuntimeError("主甲板裁剪后无法构面（points_to_face_clipped 返回 None）")
    face, points = clipped

    # 2026-11-20：从主甲板裁剪后的边界点中取 Z 最大的值，
    # 供顶部盖板流程 make_top_cover_pipeline 作为 z_mm 使用。
    mdeck_z_top = max(p.Z() for p in points) if points else None
    if mdeck_z_top is None:
        raise RuntimeError("主甲板裁剪后的边界点为空，无法得到盖板 Z 值")
    print("[MainDeck] clipped boundary max Z = %s mm" % mdeck_z_top)

    # 边界点的 Y 集合（盖板流程据此判断哪一半是“正半轴那一半”）。
    mdeck_boundary_y = sorted({round(float(p.Y()), 6) for p in points})
    print("[MainDeck] clipped boundary Y values = %s mm" % mdeck_boundary_y)
    # print(points[0].X())
    # print(points[1].X())
    # import time
    # time.sleep(1000)

    shapes = []
    shapes.append(face)
    write_iges(shapes,os.path.join(data_root, "1_maindeck_clipped.igs"))

    print("STEP1: rotate deck to XY")
    rotate_face_to_xy_plane(
        os.path.join(data_root, "1_maindeck_clipped.igs"),
        os.path.join(data_root, "2_maindeck_rotated.igs")
    )

    print("STEP2: compute angle")
    angle = get_theta.find_and_compute_plane_angle(
        os.path.join(data_root, "1_maindeck_clipped.igs")
    )
    unique_points = get_face_boundary_xyz(os.path.join(data_root, "2_maindeck_rotated.igs"))  # 这里后续需要修改
    print("STEP3: extend x edges")
    extend_edges_pipeline(os.path.join(data_root, "stepinfo/dk2_sections.json"), angle, points, os.path.join(data_root, "3_z_maindeck.igs"), os.path.join(data_root, "tmp.3docx"), os.path.join(data_root, "maindeck.3docx"), y_max, unique_points, Camber_Y,Camber_Z, D, start, end, F_E)

    print("STEP4: build planes")
    build_planes(
        os.path.join(data_root, "3_z_maindeck.igs"),
        os.path.join(data_root, "2_maindeck_rotated.igs"),
        os.path.join(data_root, "4_z_maindeck_fix.igs")
    )
    rebuild_all(
        os.path.join(data_root, "2_maindeck_rotated.igs"),
        os.path.join(data_root, "4_z_maindeck_fix.igs"),
        os.path.join(data_root, "5_clean_z_faces.igs")
    )

    print("STEP5: tilt back")
    tilt_xy_plane_from_igs(
        os.path.join(data_root, "5_clean_z_faces.igs"),
        os.path.join(data_root, "6_maindeck.igs"),
        angle
    )

    print("STEP6: refine plane")
    refine_maindeck(
        os.path.join(data_root, "6_maindeck.igs"),
        list, # 多方案输入的解析好的数值
        os.path.join(data_root, "7_refined_maindeck.igs"),
        os.path.join(data_root, "maindeck.3docx"),
        os.path.join(data_root, "maindeck_with_stiffenerd.3docx"),
        y_max
    )

    # print("PIPELINE FINISHED")
    return {
        "mdeck_z_top_mm": mdeck_z_top,
        "mdeck_boundary_y_mm": mdeck_boundary_y,
    }


if __name__ == "__main__":
    run_pipeline()
