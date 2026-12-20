"""无 JSON 入口的实际解析、参数约束和几何集成测试。"""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from multiplan.cargo.cabin.service import build_gui_cabin_targets, inspect_model, validate_targets, generate_model
from tests.unit.cargo.cabin.test_parametric import add_box, source_model


def layered_source_model(bottom=2380.0, y_edges=(0, 2730, 5250, 20370, 23100),
                         y_refs=(7770, 10290, 12810, 15330, 17850), z_refs=(13880,),
                         z_edges=(0, 2380, 5195, 22565, 23530, 30300), hull=25500):
    """近似真实原始舱室：部分层是坐标面，部分层只是参考平面。

    真实模型中 13880（3 平台）和 7770…17850 常常没有舱室坐标面，
    只有参考平面；旧实现按“可编辑平面顺序”会把 3 平台错配到 2 平台。
    """
    root = ET.Element('ocxXML')
    zr = ET.SubElement(root, 'ZRefPlanes')
    for index, value in enumerate(z_refs):
        plane = ET.SubElement(zr, 'RefPlane', id=f'zr{index}', name='Z'+str(value))
        ET.SubElement(plane, 'ReferenceLocation', numericvalue=str(value), unit='mm')
    yr = ET.SubElement(root, 'YRefPlanes')
    for index, value in enumerate(y_refs):
        plane = ET.SubElement(yr, 'RefPlane', id=f'yr{index}', name='Y'+str(value))
        ET.SubElement(plane, 'ReferenceLocation', numericvalue=str(value), unit='mm')
    z_edges = (z_edges[0], bottom) + tuple(z_edges[2:])
    for zi in range(len(z_edges)-1):
        z0, z1 = z_edges[zi], z_edges[zi+1]
        for yi in range(len(y_edges)-1):
            a, b = y_edges[yi], y_edges[yi+1]
            add_box(root, f'P{zi}_{yi}', a, b, z0, z1)
            add_box(root, f'S{zi}_{yi}', -b, 0 if a == 0 else -a, z0, z1)
        add_box(root, f'HP{zi}', y_edges[-1], hull, z0, z1)
        add_box(root, f'HS{zi}', -hull, -y_edges[-1], z0, z1)
    return root


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.source = Path(self.temporary.name)/'原始 model.3docx'
        root = source_model()
        plane = ET.SubElement(root.find('ZRefPlanes'), 'RefPlane', id='reference', name='Z4000')
        ET.SubElement(plane, 'ReferenceLocation', numericvalue='4000', unit='mm')
        ET.ElementTree(root).write(self.source)
        self.model = inspect_model(self.source)

    def key(self, axis, value):
        return next(p.key for p in self.model.planes if p.axis == axis and p.original_mm == value)

    def test_parse_defaults_and_readonly(self):
        self.assertEqual(self.model.compartment_count, 4)
        self.assertEqual(self.model.face_count, 24)
        self.assertTrue(all(p.original_mm == p.target_mm for p in self.model.planes))
        rows = {p.original_mm: p for p in self.model.planes if p.axis == 'z'}
        self.assertTrue(rows[2300].editable)
        self.assertFalse(rows[0].editable)
        self.assertFalse(rows[5000].editable)
        self.assertFalse(rows[4000].editable)
        self.assertEqual(validate_targets(self.model), {'version': 1, 'z': {'planes': []}})
        self.assertEqual(validate_targets(self.model, {p.key:str(p.target_mm) for p in self.model.planes}),
                         validate_targets(self.model))

    def test_scheme_targets_and_explicit_v5_override(self):
        automatic, _ = build_gui_cabin_targets(self.model, {
            '0.5_双层底高度': 2380,
            '0.6_4平台高度': 5195,
            '3.2_3平台高度': 13880,
            '3.1_2平台高度': 22565,
            'y_list': [0, 600],
        })
        self.assertEqual(automatic, {self.key('z', 2300): 2380,
                                     self.key('y', 500): 600})
        automatic.update({self.key('z', 2300): '2400'})
        result = validate_targets(self.model, automatic)
        self.assertEqual(result['z']['planes'], [{'from': 2300, 'to': 2400}])
        self.assertEqual(result['y']['planes'], [{'from': -500, 'to': -600},
                                                  {'from': 500, 'to': 600}])

    def test_explicit_baseline_block_overrides_default(self):
        baseline = {
            '0.5_双层底高度': 2300,
            '0.6_4平台高度': 5195,
            '3.2_3平台高度': 13880,
            '3.1_2平台高度': 22565,
            'y_list': [0, 500],
        }
        automatic, _ = build_gui_cabin_targets(self.model, {
            '0.14_舱室基准参数': baseline,
            '0.5_双层底高度': 2600,
            'y_list': [0, 700],
        })
        self.assertEqual(automatic, {self.key('z', 2300): 2600,
                                     self.key('y', 500): 700})

    def test_new_scheme_moves_original_double_bottom_automatically(self):
        original = source_model()
        source = self.source.parent / 'cabin-original-2380.3docx'
        source.write_bytes(ET.tostring(original).replace(b'2300', b'2380'))
        model = inspect_model(source)
        targets, _ = build_gui_cabin_targets(model, {
            '0.5_双层底高度': 2300,
            'y_list': [],
        })
        self.assertEqual(targets, {'z:2380.000000': 2300})
        parameters = validate_targets(model, targets)
        self.assertEqual(parameters['z']['planes'], [{'from': 2380, 'to': 2300}])
        from multiplan.cargo.cabin.parametric import prepare_source, source_planes
        generated, _ = prepare_source(ET.parse(source).getroot(), parameters)
        self.assertIn(2300, source_planes(generated, 'z'))
        self.assertNotIn(2380, source_planes(generated, 'z'))

    def test_new_scheme_exports_original_double_bottom_at_target(self):
        source = self.source.parent / 'source-2380.3docx'
        source.write_bytes(ET.tostring(source_model()).replace(b'2300', b'2380'))
        model = inspect_model(source)
        targets, _ = build_gui_cabin_targets(model, {
            '0.5_双层底高度': 2300,
            'y_list': [],
        })
        output = self.source.parent / 'updated-cabin.igs'
        report = generate_model(model, targets, output, output.with_suffix('.3docx'))
        self.assertEqual(report['closed_solids'], 4)
        self.assertTrue(report['roundtrip_valid'])
        self.assertTrue(output.is_file())
        from multiplan.cargo.cabin.parametric import source_planes
        result = ET.parse(output.with_suffix('.3docx')).getroot()
        self.assertIn(2300, source_planes(result, 'z'))
        self.assertNotIn(2380, source_planes(result, 'z'))

    def test_multiple_changes_and_synchronized_y(self):
        p = validate_targets(self.model, {self.key('z',2300):'2380', self.key('y',500):'600'})
        self.assertEqual(p['z']['planes'], [{'from':2300,'to':2380}])
        self.assertEqual(p['y']['planes'], [{'from':-500,'to':-600}, {'from':500,'to':600}])
        self.assertTrue(p['y']['symmetric'])
        from multiplan.cargo.cabin.parametric import prepare_source, source_planes
        generated, _ = prepare_source(ET.parse(self.source).getroot(), p)
        self.assertIn(-600, source_planes(generated, 'y'))
        self.assertIn(600, source_planes(generated, 'y'))

    def test_negative_side_sync_and_conflicting_targets(self):
        positive, negative = self.key('y',500), self.key('y',-500)
        p = validate_targets(self.model, {negative:-650})
        self.assertEqual(p['y']['planes'], [{'from':-500,'to':-650}, {'from':500,'to':650}])
        full = {p.key:p.original_mm for p in self.model.planes}
        full[positive] = 650
        self.assertEqual(validate_targets(self.model, full), p)
        with self.assertRaisesRegex(ValueError, '冲突'):
            validate_targets(self.model, {positive:600, negative:-650})
        with self.assertRaises(ValueError):
            validate_targets(self.model, {positive:-600})
        near = validate_targets(self.model, {positive:600, negative:-600.0000001})
        self.assertEqual(near['y']['planes'], [{'from':-500,'to':-600}, {'from':500,'to':600}])

    def test_unpaired_y_is_readonly(self):
        root = source_model()
        for comp in list(root.findall('Compartment')):
            if comp.get('name').startswith('S'):
                root.remove(comp)
        ET.ElementTree(root).write(self.source)
        model = inspect_model(self.source)
        self.assertFalse(any(p.editable for p in model.planes if p.axis == 'y'))

    def test_invalid_unknown_readonly_and_crossing(self):
        key = self.key('z',2300)
        for values in ({key:''}, {key:'nan'}, {key:'inf'}, {key:True}, {key:4100},
                       {'missing':12}, {self.key('z',0):1}, {self.key('z',4000):4100}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                validate_targets(self.model, values)

    def test_changed_source_rejected_before_output(self):
        self.source.write_bytes(self.source.read_bytes()+b'\n')
        output = self.source.parent/'result.igs'
        with self.assertRaisesRegex(ValueError, '重新加载'):
            generate_model(self.model, {}, output)
        self.assertFalse(output.exists())

    def test_unsupported_input_rejected_on_load(self):
        self.source.write_text('IGES is not XML')
        with self.assertRaisesRegex(ValueError, 'OCX XML'):
            inspect_model(self.source)
        root = source_model()
        ET.SubElement(root, 'Panel')
        ET.ElementTree(root).write(self.source)
        with self.assertRaisesRegex(ValueError, 'Panel'):
            inspect_model(self.source)

    def test_generate_defaults_and_multiple_targets_without_config(self):
        before = self.source.read_bytes()
        for name, changes, expected in (
            ('unchanged', {}, 2300),
            ('modified', {self.key('z',2300):2380, self.key('y',500):600}, 2380)):
            with self.subTest(name=name):
                output = self.source.parent/(name+'.igs')
                report = generate_model(self.model, changes, output)
                self.assertEqual(report['closed_solids'],4)
                self.assertTrue(report['independence_checks']['passed'])
                self.assertTrue(report['roundtrip_valid'])
                for suffix in ('.igs', '.ocx', '.report.json', '.parameters.json'):
                    self.assertTrue(output.with_suffix(suffix).is_file())
                from multiplan.cargo.cabin.parametric import source_planes
                result = ET.parse(output.with_suffix('.ocx')).getroot()
                self.assertIn(expected, source_planes(result, 'z'))
                self.assertIn(-600 if changes else -500, source_planes(result, 'y'))
                self.assertEqual(self.source.read_bytes(), before)


    def test_realistic_scheme_mapping_uses_baseline_coordinates(self):
        source = self.source.parent / 'layered.3docx'
        ET.ElementTree(layered_source_model()).write(source)
        model = inspect_model(source)
        targets, messages = build_gui_cabin_targets(model, {
            '0.5_双层底高度': 2300,
            '0.6_4平台高度': 5295,
            '3.2_3平台高度': 13980,
            '3.1_2平台高度': 22665,
            'y_list': [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23050],
        })
        self.assertEqual(targets, {
            'z:2380.000000': 2300,
            'z:5195.000000': 5295,
            'z:13880.000000': 13980,
            'z:22565.000000': 22665,
            'y:23100.000000': 23050,
        })
        self.assertNotIn('z:23530.000000', targets)
        self.assertTrue(any('基准 Z=2380' in message for message in messages))

    def test_double_shell_width_maps_half_breadth_minus_width(self):
        # 船宽 56000 → 半船宽 28000；内壳面 28000-2400=25600 → 28000-2450=25550
        source = self.source.parent / 'wide-hull.3docx'
        ET.ElementTree(layered_source_model(
            y_edges=(0, 2730, 5250, 20370, 25600), hull=28000,
        )).write(source)
        model = inspect_model(source)
        scheme = {
            '0.7_双壳宽度': 2450,
            'y_list': [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 25550],
        }
        explicit, messages = build_gui_cabin_targets(
            model, dict(scheme, hull_half_breadth=28000))
        self.assertEqual(explicit, {'y:25600.000000': 25550})
        self.assertTrue(any('半船宽 28000' in message for message in messages))
        self.assertTrue(any('25600' in message and '25550' in message for message in messages))

        # 不显式给半船宽时，也应能从 y_list 末项 + 双壳宽度反推 28000。
        derived, _ = build_gui_cabin_targets(model, scheme)
        self.assertEqual(derived, {'y:25600.000000': 25550})

        # 方案没有 0.7 时，仍可用半船宽 + y_list 末项定位内壳面。
        no_width, _ = build_gui_cabin_targets(
            model,
            {'y_list': [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 25550]},
            hull_half_breadth=28000)
        self.assertEqual(no_width, {'y:25600.000000': 25550})

    def test_default_scheme_does_not_move_anything(self):
        source = self.source.parent / 'layered-default.3docx'
        ET.ElementTree(layered_source_model()).write(source)
        model = inspect_model(source)
        targets, _ = build_gui_cabin_targets(model, {
            '0.5_双层底高度': 2380,
            '0.6_4平台高度': 5195,
            '3.2_3平台高度': 13880,
            '3.1_2平台高度': 22565,
            'y_list': [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23100],
        })
        self.assertEqual(targets, {})
        self.assertEqual(validate_targets(model, targets, allow_auto=True),
                         {'version': 1, 'z': {'planes': []}})

    def test_legacy_source_with_different_bottom_and_y_stations(self):
        source = self.source.parent / 'layered-legacy.3docx'
        ET.ElementTree(layered_source_model(
            bottom=2300,
            y_edges=(0, 2930, 5450, 20570, 23100),
        )).write(source)
        model = inspect_model(source)
        targets, messages = build_gui_cabin_targets(model, {
            '0.5_双层底高度': 2400,
            '0.6_4平台高度': 5195,
            '3.2_3平台高度': 13880,
            '3.1_2平台高度': 22565,
            'y_list': [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23100],
        })
        self.assertEqual(targets['z:2300.000000'], 2400)
        self.assertEqual(targets['y:2930.000000'], 2730)
        self.assertTrue(any('基准 Z=2380' in message for message in messages))
        self.assertTrue(any('原 2300' in message for message in messages))

    def test_changed_parameter_without_plane_is_an_error(self):
        with self.assertRaisesRegex(ValueError, '0.6_4平台高度'):
            build_gui_cabin_targets(self.model, {
                '0.5_双层底高度': 2380,
                '0.6_4平台高度': 6200,
                'y_list': [],
            })

    def test_generated_cabin_tracks_all_changed_coordinates(self):
        source = self.source.parent / 'layered-generate.3docx'
        ET.ElementTree(layered_source_model()).write(source)
        model = inspect_model(source)
        targets, _ = build_gui_cabin_targets(model, {
            '0.5_双层底高度': 2300,
            '0.6_4平台高度': 5295,
            '3.2_3平台高度': 13980,
            '3.1_2平台高度': 22665,
            'y_list': [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23050],
        })
        output = self.source.parent / 'layered-result.igs'
        report = generate_model(model, targets, output, output.with_suffix('.3docx'),
                                allow_auto=True)
        self.assertTrue(report['roundtrip_valid'])
        from multiplan.cargo.cabin.parametric import reference_positions, source_planes
        result = ET.parse(output.with_suffix('.3docx')).getroot()
        z_planes = source_planes(result, 'z')
        self.assertIn(2300, z_planes)
        self.assertIn(5295, z_planes)
        self.assertIn(22665, z_planes)
        self.assertIn(23530, z_planes)
        self.assertNotIn(2380, z_planes)
        self.assertNotIn(5195, z_planes)
        self.assertIn(13980, reference_positions(result, 'z'))
        self.assertNotIn(13880, reference_positions(result, 'z'))
        self.assertIn(23050, source_planes(result, 'y'))


if __name__ == '__main__':
    unittest.main()
