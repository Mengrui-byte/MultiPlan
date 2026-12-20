"""用已知面积的裁剪面验证转换器；使用与主脚本相同的 pythonocc 环境运行。"""
import unittest
import xml.etree.ElementTree as ET

import multiplan.cargo.cabin.ocx_to_iges as converter


def rectangle_face(reverse=False, unit="Um"):
    # 支撑面 10 m × 8 m；实际边界只围住内部 4 m × 3 m。
    # U/V 控制点数量不同，用于识别控制点转置错误。
    factor = 1 if unit == "Um" else 1000
    node = ET.Element("CompartmentFace", id="analytic_rectangle")
    geometry = ET.SubElement(node, "UnboundedGeometry")
    surface = ET.SubElement(geometry, "NURBSSurface")
    ET.SubElement(surface, "U_NURBSproperties", degree="2", numCtrlPts="3", numKnots="6")
    ET.SubElement(surface, "UknotVector", value="0 0 0 1 1 1")
    ET.SubElement(surface, "V_NURBSproperties", degree="1", numCtrlPts="2", numKnots="4")
    ET.SubElement(surface, "VknotVector", value="0 0 1 1")
    poles = ET.SubElement(surface, "ControlPtList")
    for y in (0, 8):
        for x in (0, 5, 10):
            ET.SubElement(poles, "ControlPoint", coordinates=f"{x*factor} {y*factor} {2*factor}", unit=unit)
    boundary = ET.SubElement(node, "FaceBoundaryCurve")
    curve = ET.SubElement(boundary, "NURBS3D")
    ET.SubElement(curve, "NURBSproperties", degree="1", numCtrlPts="5", numKnots="7")
    ET.SubElement(curve, "KnotVector", value="0 0 1 2 3 4 4")
    poles = ET.SubElement(curve, "ControlPtList")
    points = [(2, 1), (6, 1), (6, 4), (2, 4), (2, 1)]
    if reverse:
        points.reverse()
    for x, y in points:
        ET.SubElement(poles, "ControlPoint", coordinates=f"{x*factor} {y*factor} {2*factor}", unit=unit)
    return node


class ConversionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.occ = converter.load_occ()

    def test_trimmed_area_units_and_both_orientations(self):
        for unit in ("Um", "mm"):
            for reverse in (False, True):
                with self.subTest(unit=unit, reverse=reverse):
                    face = converter.build_face(rectangle_face(reverse, unit), self.occ, 0.001)
                    summary = converter.shape_summary(face, self.occ)
                    self.assertTrue(summary["valid"])
                    self.assertAlmostEqual(summary["area_mm2"], 12_000_000, delta=0.01)
                    for got, expected in zip(summary["bounds_mm"], (2000, 1000, 2000, 6000, 4000, 2000)):
                        self.assertAlmostEqual(got, expected, delta=0.001)

    def test_open_boundary_rejected(self):
        node = rectangle_face()
        points = node.findall("{*}FaceBoundaryCurve/{*}NURBS3D/{*}ControlPtList/{*}ControlPoint")
        points[-1].set("coordinates", "2 2 2")
        with self.assertRaisesRegex(ValueError, "未闭合"):
            converter.build_face(node, self.occ, 0.001)

    def test_invalid_knots_rejected(self):
        node = rectangle_face().find("{*}UnboundedGeometry/{*}NURBSSurface")
        node.find("{*}UknotVector").set("value", "0 0 1 0 1 1")
        with self.assertRaisesRegex(ValueError, "单调"):
            converter.build_surface(node, self.occ)


if __name__ == "__main__":
    unittest.main()
