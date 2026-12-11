from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.TopoDS import TopoDS_Shape, topods
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.gp import gp_Dir
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.BRepGProp import BRepGProp_Face
from OCC.Core.gp import gp_Vec
import math
import Z_template.dk1_tilt as dk1_tilt
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static

def read_igs_file(filename):
    """读取 IGS 文件并返回 TopoDS_Shape"""
    if not filename.lower().endswith('.igs') and not filename.lower().endswith('.iges'):
        raise ValueError("文件必须是 .igs 或 .iges 格式")
    reader = IGESControl_Reader()
    status = reader.ReadFile(filename)
    if status != 1:
        raise RuntimeError(f"无法读取 IGS 文件: {filename}")
    reader.TransferRoots()
    shape = reader.Shape()
    if shape.IsNull():
        raise RuntimeError("IGS 文件中无有效几何")
    return shape


def vector_angle_deg(v1, v2):
    """计算两个 gp_Vec 向量之间的夹角（度）"""
    dot = v1.Dot(v2)
    mag1 = v1.Magnitude()
    mag2 = v2.Magnitude()
    if mag1 < 1e-9 or mag2 < 1e-9:
        return 0.0
    cos_angle = dot / (mag1 * mag2)
    # 限制范围，防止浮点误差导致 acos 失败
    cos_angle = max(-1.0, min(1.0, cos_angle))
    return math.degrees(math.acos(cos_angle))


def compute_plane_angle_with_xy(face):
    """
    计算一个平面 Face 与 XY 平面（Z 平行面）的夹角
    :param face: TopoDS_Face
    :return: 角度（度），若非平面则返回 None
    """
    surf = BRepAdaptor_Surface(face, True)
    if surf.GetType() != GeomAbs_Plane:
        return None

    # 获取平面法向量
    gp_pln = surf.Plane()  # gp_Pln
    normal = gp_pln.Axis().Direction()  # gp_Dir
    normal_vec = gp_Vec(normal)

    # Z 轴方向
    z_dir = gp_Vec(0, 0, 1)

    # 计算法向量与 Z 轴的夹角
    angle_with_z = vector_angle_deg(normal_vec, z_dir)

    # 平面与 XY 平面的夹角 = 法向量与 Z 轴的夹角
    # 因为 XY 平面的法向量就是 Z 轴
    return angle_with_z


def find_and_compute_plane_angle(igs_file):
    """
    读取 IGS 文件，查找所有平面，计算它们与 XY 平面的夹角
    """
    shape: TopoDS_Shape = read_igs_file(igs_file)

    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    face_count = 0
    planar_found = False

    while explorer.More():
        face = topods.Face(explorer.Current())
        angle = compute_plane_angle_with_xy(face)
        if angle is not None:
            face_count += 1
            print(f"📌 平面 #{face_count}: 与 XY 平面夹角 = {angle:.6f}°")
            planar_found = True
        explorer.Next()

    if not planar_found:
        print("❌ 文件中未找到任何平面")
        return None

    # 如果只有一个平面，返回其角度
    if face_count == 1:
        return angle

    # 多个平面时返回最小角度或可扩展为列表
    return None  # 可根据需求修改


# ========================
# 使用示例
# ========================
if __name__ == "__main__":
    # import sys

    # if len(sys.argv) != 2:
    #     print("用法: python script.py <input.igs>")
    #     sys.exit(1)

    # igs_file = sys.argv[1]
    # try:
    #     angle = find_and_compute_plane_angle(igs_file)
    #     if angle is not None:
    #         print(f"✅ 唯一平面与 Z 方向平行面（XY 平面）夹角: {angle:.6f}°")
    # except Exception as e:
    #     print(f"❌ 错误: {e}")
    #     import traceback
    #     traceback.print_exc()
    pass