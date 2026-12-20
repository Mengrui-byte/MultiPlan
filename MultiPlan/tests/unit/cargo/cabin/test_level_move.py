"""验证已知尺寸的舱室：水平层移动、跨层舱壁、体积、镜像和 IGES 回读。"""
from pathlib import Path
import math
import tempfile
import unittest

from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCC.Core.TopAbs import TopAbs_IN, TopAbs_OUT
from OCC.Core.BRepClass3d import BRepClass3d_SolidClassifier
from OCC.Core.gp import gp_Pnt

import multiplan.cargo.cabin.level_move as move
from multiplan.cargo.cabin.ocx_to_iges import mirror_y, shape_summary


class MoveZTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.occ = move.load_occ()

    def test_crossing_wall_stays_closed_and_fixed_extents(self):
        box = BRepPrimAPI_MakeBox(gp_Pnt(100, 200, 0), 1000, 1200, 5000).Solid()
        result = move.deform_solid(box, 2300, 2380, 0, 5000, self.occ, 0.001)
        summary = shape_summary(result, self.occ)
        self.assertTrue(summary['valid'])
        self.assertAlmostEqual(summary['volume_mm3'], 6e9, delta=1)
        for got, expected in zip(summary['bounds_mm'], (100, 200, 0, 1100, 1400, 5000)):
            self.assertAlmostEqual(got, expected, delta=0.001)

    def test_target_plane_and_mirrored_compartment(self):
        box = BRepPrimAPI_MakeBox(gp_Pnt(100, 200, 0), 1000, 1200, 2300).Solid()
        result = move.deform_solid(box, 2300, 2380, 0, 5000, self.occ, 0.001)
        summary = shape_summary(result, self.occ)
        self.assertAlmostEqual(summary['volume_mm3'], 1000*1200*2380, delta=1)
        self.assertEqual(move.horizontal_faces([result], 2380, self.occ), 1)
        mirrored = mirror_y(result, self.occ)
        mirror_summary = shape_summary(mirrored, self.occ)
        self.assertTrue(mirror_summary['valid'])
        self.assertAlmostEqual(summary['volume_mm3'], mirror_summary['volume_mm3'], delta=1)
        self.assertAlmostEqual(mirror_summary['bounds_mm'][1], -1400, delta=0.001)
        self.assertAlmostEqual(mirror_summary['bounds_mm'][4], -200, delta=0.001)

    def test_through_hole_is_preserved(self):
        box = BRepPrimAPI_MakeBox(gp_Pnt(-500, -500, 0), 1000, 1000, 5000).Solid()
        cylinder = BRepPrimAPI_MakeCylinder(100, 5000).Solid()
        cut = BRepAlgoAPI_Cut(box, cylinder)
        self.assertTrue(cut.IsDone())
        solid = move.shapes_of_type(cut.Shape(), self.occ['TopAbs'].TopAbs_SOLID, self.occ)[0]
        result = move.deform_solid(solid, 2300, 2380, 0, 5000, self.occ, 0.001)
        summary = shape_summary(result, self.occ)
        self.assertTrue(summary['valid'])
        # 曲面体积使用相对精度 1e-8 的自适应积分。
        self.assertTrue(math.isclose(summary['volume_mm3'], (1e6-math.pi*100**2)*5000,
                                     rel_tol=1e-8))
        for z in (1000, 2380, 4000):
            for x, expected in ((0, TopAbs_OUT), (200, TopAbs_IN)):
                classifier = BRepClass3d_SolidClassifier(result, gp_Pnt(x, 0, z), 0.001)
                self.assertEqual(classifier.State(), expected)

    def test_trimmed_range_excludes_surface_outside_wire(self):
        from OCC.Core.Geom import Geom_BezierSurface, Geom_BezierCurve
        from OCC.Core.TColgp import TColgp_Array2OfPnt, TColgp_Array1OfPnt
        api = self.occ['BRepBuilderAPI']
        poles = TColgp_Array2OfPnt(1, 2, 1, 2)
        for i, u in enumerate((0, 10), 1):
            for j, v in enumerate((0, 10), 1):
                poles.SetValue(i, j, gp_Pnt(u, v, u*v))
        surface = Geom_BezierSurface(poles)  # 全支撑面最高 Z=100。
        curve_poles = TColgp_Array1OfPnt(1, 3)
        for i, p in enumerate(((10,0,0),(5,5,50),(0,10,0)), 1):
            curve_poles.SetValue(i, gp_Pnt(*p))
        wire = api.BRepBuilderAPI_MakeWire()
        wire.Add(api.BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0), gp_Pnt(10,0,0)).Edge())
        wire.Add(api.BRepBuilderAPI_MakeEdge(Geom_BezierCurve(curve_poles)).Edge())
        wire.Add(api.BRepBuilderAPI_MakeEdge(gp_Pnt(0,10,0), gp_Pnt(0,0,0)).Edge())
        face = api.BRepBuilderAPI_MakeFace(surface, wire.Wire(), False).Face()
        fixer = self.occ['ShapeFix'].ShapeFix_Face(face)
        fixer.Perform()
        low, high = move.trimmed_axis_range(fixer.Face(), 2, self.occ)
        self.assertAlmostEqual(low, 0, delta=1e-6)
        self.assertAlmostEqual(high, 25, delta=1e-6)  # 裁剪三角域 u+v<=10 的真实最大值。

    def test_y_split_uses_plane_coordinates_and_keeps_closed(self):
        box = BRepPrimAPI_MakeBox(gp_Pnt(177000, 19000, 100), 2000, 6500, 3000).Solid()
        result = move.deform_solid(box, 20370, 20470, -25500, 25500,
                                  self.occ, 0.001, axis=1)
        summary = shape_summary(result, self.occ)
        self.assertTrue(summary['valid'])
        expected_min = move.map_z(19000, 20370, 20470, -25500, 25500)
        self.assertAlmostEqual(summary['volume_mm3'], 2000*(25500-expected_min)*3000, delta=1)
        self.assertAlmostEqual(summary['bounds_mm'][0], 177000, delta=0.001)
        self.assertAlmostEqual(summary['bounds_mm'][5], 3100, delta=0.001)

    def test_roundtrip_limits_do_not_hide_geometry_changes(self):
        before = dict(valid=True, faces=6, volume_mm3=1e9, area_mm2=6e6,
                      bounds_mm=[0, 0, 0, 1000, 1000, 1000])
        after = dict(before, volume_mm3=1e9+1e5)
        metrics = move.check_roundtrip(before, after, 1.0, 0.001)
        self.assertAlmostEqual(metrics['relative_volume_error'], 0.0001)
        with self.assertRaisesRegex(RuntimeError, '超限'):
            move.check_roundtrip(before, after, 1.0, 1e-5)
        for changed in (dict(before, faces=5), dict(before, valid=False),
                        dict(before, volume_mm3=-1), dict(before, volume_mm3=1.01e9),
                        dict(before, area_mm2=6.1e6),
                        dict(before, bounds_mm=[0, 0, 0, 1002, 1000, 1000])):
            with self.subTest(changed=changed), self.assertRaises(RuntimeError):
                move.check_roundtrip(before, changed, 1.0, 0.001)

    def test_iges_roundtrip_three_compartments(self):
        solids = [
            BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 1000, 1000, 2300).Solid(),
            BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 2300), 1000, 1000, 2700).Solid(),
            BRepPrimAPI_MakeBox(gp_Pnt(0, -1000, 0), 1000, 1000, 5000).Solid(),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            source, output = Path(tmp)/'source.igs', Path(tmp)/'result.igs'
            writer = self.occ['IGESControl'].IGESControl_Writer('MM', 1)
            for solid in solids:
                self.assertTrue(writer.AddShape(solid))
            self.assertTrue(writer.Write(str(source)))
            report = move.modify(source, output, tolerance=0.001)
            self.assertEqual(report['closed_solids'], 3)
            self.assertEqual(report['modified_target_faces'], 2)
            self.assertEqual(report['remaining_old_target_faces'], 0)
            self.assertTrue(report['roundtrip_valid'])
            self.assertTrue(output.is_file())
            _, imported = move.read_solids(output, self.occ)
            for solid, volume in zip(imported, (2.38e9, 2.62e9, 5e9)):
                self.assertAlmostEqual(shape_summary(solid, self.occ)['volume_mm3'], volume, delta=1)
            self.assertAlmostEqual(move.bounds(imported[0], self.occ)[5],
                                   move.bounds(imported[1], self.occ)[2], delta=0.001)
            with self.assertRaisesRegex(ValueError, '严格位于'):
                move.modify(source, output, new_z=6000)


if __name__ == '__main__':
    unittest.main()
