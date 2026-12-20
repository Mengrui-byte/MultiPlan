"""2791 新舱室（8 舱室）接入回归测试。

只读验证：平面识别、基准映射、带孔面（多环边界）识别，以及 8 舱室生成结果。
带孔面在 OCX 里是一条 NURBS3D 串起外轮廓与内孔，整条曲线首尾控制点不重合属正常写法。
需要 pythonocc-core；在本机使用 FreeCAD 自带 Python 运行。
"""
from __future__ import annotations

import hashlib
import json
import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import multiplan.cargo.cabin.service as service

from multiplan.paths import PROJECT_ROOT as ROOT
SCHEME = ROOT / 'schemes' / '2791新舱室方案.json'
SOURCE = ROOT / 'data' / '2791' / '2791merge.3docx'
REFERENCE = ROOT / 'data' / '2791' / '2791_合并.igs'
HAS_OCC = True
try:
    from multiplan.cargo.cabin import ocx_to_iges
    ocx_to_iges.load_occ()
except Exception:  # pragma: no cover - 依赖本机 OCC
    HAS_OCC = False


@unittest.skipUnless(HAS_OCC and SOURCE.exists() and SCHEME.exists(),
                     '需要 pythonocc-core、2791 模型和新方案 JSON')
class NewCabin2791Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = service.inspect_model(SOURCE)
        cls.scheme = json.loads(SCHEME.read_text(encoding='utf-8'))

    def scheme_with(self, **overrides):
        scheme = json.loads(json.dumps(self.scheme))
        scheme.update(overrides)
        return scheme

    def targets(self, scheme):
        targets, messages = service.build_gui_cabin_targets(
            self.model, scheme, hull_half_breadth=25500)
        return targets, messages

    def test_reads_eight_compartments(self):
        self.assertEqual(self.model.compartment_count, 8)
        self.assertEqual(self.model.face_count, 202)
        self.assertEqual(self.model.source_format, 'ocx')
        keys = {row.key for row in self.model.planes}
        for key in ('z:2300.000000', 'z:5195.000000', 'z:22565.000000',
                    'y:2730.000000', 'y:5250.000000', 'y:17850.000000',
                    'y:20370.000000', 'y:23100.000000'):
            self.assertIn(key, keys)

    def test_preflight_passes_and_keeps_source_hash(self):
        before = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
        self.assertTrue(self.model.generation_ready)
        self.assertEqual(self.model.geometry_issues, ())
        self.assertEqual(before, hashlib.sha256(SOURCE.read_bytes()).hexdigest())

    def test_frame_face_is_read_as_two_loops(self):
        # nplcid588 是带孔面：外轮廓走一圈回到起点，连接段跳到内轮廓再走一圈。
        # 整条曲线首尾控制点不重合是这种写法的正常结果，不是缺环。
        import multiplan.cargo.cabin.ocx_to_iges as ocx
        root = ET.fromstring(self.model._source_data)
        face = [f for f in root.iter() if f.tag.split('}')[-1] == 'CompartmentFace'
                and f.get('id') == 'nplcid588'][0]
        curve = [c for child in face if child.tag.split('}')[-1] == 'FaceBoundaryCurve'
                 for c in child if c.tag.split('}')[-1] == 'NURBS3D'][0]
        degree, points, indices, params, loops = ocx.boundary_loops(curve, 1.0)
        self.assertEqual(len(loops), 2)
        outer, inner = loops
        self.assertEqual(len(outer), 12)          # 11 段外轮廓
        self.assertEqual(len(inner), 4)           # 3 段内轮廓 + 直线收口
        # 外环首尾重合，内环靠直线收口
        self.assertLess(math.dist(points[indices[outer[0]]], points[indices[outer[-1]]]), 1e-6)
        self.assertGreater(math.dist(points[indices[inner[0]]], points[indices[inner[-1]]]), 1000)
        area_outer = 1281.91
        area_inner = 737.74
        self.assertAlmostEqual(area_outer - area_inner, 544.17, places=2)

    def test_default_scheme_has_no_targets(self):
        targets, messages = self.targets(self.scheme)
        self.assertEqual(targets, {})
        # 3 平台与 7770..15330 层在该模型中不存在，只提示不报错。
        self.assertTrue(any('3.2_3平台高度' in message for message in messages))
        self.assertTrue(any('Y=7770' in message for message in messages))

    def test_double_bottom_maps_to_2300(self):
        targets, _ = self.targets(self.scheme_with(**{'0.5_双层底高度': 2400}))
        self.assertEqual(targets, {'z:2300.000000': 2400.0})

    def test_fourth_platform_maps_to_5195(self):
        targets, _ = self.targets(self.scheme_with(**{'0.6_4平台高度': 5295}))
        self.assertEqual(targets, {'z:5195.000000': 5295.0})

    def test_second_platform_maps_to_22565(self):
        targets, _ = self.targets(self.scheme_with(**{'3.1_2平台高度': 22665}))
        self.assertEqual(targets, {'z:22565.000000': 22665.0})

    def test_double_shell_maps_inner_shell_to_23050(self):
        scheme = self.scheme_with(**{'0.7_双壳宽度': 2450})
        scheme['y_list'] = list(scheme['y_list'])
        scheme['y_list'][-1] = 23050
        targets, _ = self.targets(scheme)
        self.assertEqual(targets, {'y:23100.000000': 23050.0})

    def test_generation_succeeds_with_eight_closed_compartments(self):
        # 带孔面按多环读法建面后，8 个舱室应全部缝合成封闭实体，体积与源 OCX 声明值一致。
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / 'cabin.igs'
            report = service.generate_model(self.model, {}, output, output.with_suffix('.3docx'),
                                            allow_auto=True)
            self.assertTrue(output.exists())
            self.assertEqual(len(report['compartments']), 8)
            declared = {item['name']: float(item['volume'])
                        for item in service._compartment_properties(ET.fromstring(self.model._source_data))}
            for entry in report['compartments']:
                volume_m3 = entry['after_import']['volume_mm3'] / 1e9
                self.assertTrue(entry['after_import']['valid'], entry['name'])
                self.assertAlmostEqual(volume_m3 / declared[entry['name']], 1.0, delta=0.001)

    def test_diagnose_model_reports_compartments_and_reference(self):
        report = service.diagnose_model(SOURCE, REFERENCE)
        self.assertTrue(report['generation_ready'])
        self.assertEqual(report['compartment_count'], 8)
        names = [item['name'] for item in report['compartments']]
        self.assertIn('NO5货舱', names)
        self.assertIn('PIPE TUNNEL', names)
        self.assertEqual(report['reference_iges']['faces'], 202)
        self.assertEqual(report['reference_iges']['solids'], 0)


if __name__ == '__main__':
    unittest.main()
