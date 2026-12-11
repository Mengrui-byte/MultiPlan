
import os
import sys
from pathlib import Path

parent_dir = Path(__file__).resolve().parent
sys.path.insert(0, str(parent_dir))
from Z_template import dk1_oval 
from OCC.Core.Interface import Interface_Static
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from hatchc import hc
# from merge import mergeall
from ztemplate_hatch828 import extend_edges_pipeline
from ztemplate_fix import build_planes
from expend_all import rebuild_all
from finehatch import refine_hatch_coaming


def run_pipeline(
        data_root,
        D,
        Camber_Y,
        Camber_Z,
        W,
        y_max,
        cangkouwei_z,
        start,
        end,
        B, 
        Hatch_Y, 
        E, 
        St_Y
):

    # print("STEP1: generate DK wires")
    # writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # z = 32050
    # y = 23080

    # rib_positions = [
    #     (90300.0, 92250.0),
    #     (104850.0, 106800.0),
    #     (119400.0, 121350.0),
    #     (133950.0, 135900.0),
    #     (148500.0, 150450.0),
    #     (163050.0, 165000.0),
    #     (177600.0, 179550.0),
    #     (192150.0, 194100.0),
    #     (206700.0, 208650.0),
    #     (221250.0, 223600.0),
    #     (236200.0, 238300.0),
    #     (247500.0, 249450.0),
    #     (262050.0, 264000.0),
    #     (276600.0, 278550.0),
    #     (291150.0, 293100.0),
    #     (305700.0, 307650.0),
    #     (320250.0, 322200.0),
    # ]

    # for x1, x2 in rib_positions:
    #     wire = dk1_oval.make_dk2(z, y, y, x1, x2,d2=0,d7=0)
    #     writer.AddShape(wire)

    # writer.Write("z_maindeck.igs")

    print("STEP2: extend x edges")
    extend_edges_pipeline(
        os.path.join(data_root, "stepinfo\dk2_sections.json"),
        os.path.join(data_root, "z_hatch_coaming.igs"),
        os.path.join(data_root, "tmp.3docx"),
        os.path.join(data_root, "hatch_coaming.3docx"),
        y_max,
        cangkouwei_z,
        data_root,
        start,
        end
    )

    print("STEP3: build hatch")
    pafilename = os.path.join(data_root, "hatchcoaming_mdeck_parameter.xlsx")
    hc(data_root, D, Camber_Y, Camber_Z, W, cangkouwei_z, start, end, B, Hatch_Y, E, St_Y)

    print("STEP4: build planes")
    build_planes(
        os.path.join(data_root, "z_hatch_coaming.igs"),
        os.path.join(data_root, "hatchface.igs"),
         os.path.join(data_root, "z_hatch_coaming_fix.igs")
    )
    rebuild_all(
        os.path.join(data_root, "hatchface.igs"),
        os.path.join(data_root, "z_hatch_coaming_fix.igs"),
        os.path.join(data_root, "hfinal_faces.igs")
    )

    refine_hatch_coaming(
        os.path.join(data_root, "hfinal_faces.igs"),
        os.path.join(data_root, "hfinal_faces_refined.igs"),
        os.path.join(data_root, "hfinal_faces_refined.igs"),
        os.path.join(data_root, "hatch_coaming.3docx"),
        os.path.join(data_root, "hatch_coaming_with_stiffenerd.3docx")
    )

    # mergeall(
    #     "hatchline.igs",
    #     "hfinal_faces.igs",
    #     "coaming.igs",
    #     "hatchcoaming.igs"
    # )

    # print("PIPELINE FINISHED")


if __name__ == "__main__":
    run_pipeline()