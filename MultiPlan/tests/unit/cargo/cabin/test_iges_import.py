"""真实 OCC 交换：IGES/OCX 双入口、同步坐标、曲面型 IGES 与输入保护。"""
import hashlib
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from multiplan.cargo.cabin.service import inspect_model, generate_model
from tests.unit.cargo.cabin.test_parametric import source_model
from multiplan.cargo.cabin.ocx_to_iges import load_occ, convert, shape_summary
from multiplan.cargo.cabin.level_move import read_solids, shapes_of_type


class IgesImportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        self.occ = load_occ()

    def write_iges(self, shapes, name='input.iges', mode=1, unit='MM'):
        source = self.folder/name
        writer = self.occ['IGESControl'].IGESControl_Writer(unit, mode)
        for shape in shapes:
            self.assertTrue(writer.AddShape(shape))
        self.assertTrue(writer.Write(str(source)))
        return source

    def test_iges_edit_and_both_formats_reimport(self):
        source = self.folder/'original.ocx'
        ET.ElementTree(source_model()).write(source)
        iges = self.folder/'original.igs'
        convert(source, iges)
        model = inspect_model(iges)
        self.assertEqual((model.source_format,model.compartment_count,model.face_count), ('iges',4,24))
        before = iges.read_bytes()
        targets = {p.key:600 if p.axis == 'y' else 2380 for p in model.planes
                   if (p.axis,p.original_mm) in (('y',500),('z',2300))}
        output = self.folder/'changed.iges'
        report = generate_model(model, targets, output)
        self.assertEqual(report['source_sha256'], hashlib.sha256(before).hexdigest())
        self.assertTrue(report['symmetric_y'])
        self.assertTrue(report['import']['geometry_only'])
        self.assertFalse(report['ocx_format']['ids_units_and_metadata_preserved'])
        self.assertEqual(iges.read_bytes(),before)
        for path in (output, output.with_suffix('.ocx')):
            result = inspect_model(path)
            self.assertEqual((result.compartment_count,result.face_count),(4,24))
            self.assertEqual({p.original_mm for p in result.planes if p.axis=='y'}, {-1000,-600,600,1000})
            self.assertIn(2380, {p.original_mm for p in result.planes if p.axis=='z'})
        from multiplan.cargo.cabin.iges_import import OCX_NAMESPACE, UNITS_NAMESPACE
        xml = ET.parse(output.with_suffix('.ocx')).getroot()
        self.assertEqual(xml.tag, '{'+OCX_NAMESPACE+'}ocxXML')
        self.assertEqual(xml.get('schemaVersion'), '3.1.0')
        self.assertEqual(len(xml.findall('{*}Vessel/{*}Arrangement/{*}Compartment')), 4)
        unit_ids = {n.get('{http://www.w3.org/XML/1998/namespace}id')
                    for n in xml.findall('.//{'+UNITS_NAMESPACE+'}Unit')}
        self.assertTrue({n.get('unit') for n in xml.iter()
                         if n.tag.startswith('{'+OCX_NAMESPACE+'}') and n.get('unit')} <= unit_ids)
        _, solids = read_solids(output, self.occ)
        for solid, volume in zip(solids, (952e6,1048e6,952e6,1048e6)):
            self.assertAlmostEqual(shape_summary(solid,self.occ)['volume_mm3'],volume,delta=1)
        with self.assertRaisesRegex(ValueError,'覆盖'):
            generate_model(model, {}, iges)
        iges.write_bytes(before+b'\n')
        with self.assertRaisesRegex(ValueError,'重新加载'):
            generate_model(model, {}, self.folder/'stale.igs')

    def test_surface_iges_sews_closed_compartment(self):
        from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
        solid = BRepPrimAPI_MakeBox(1000,2000,3000).Solid()
        faces = shapes_of_type(solid,self.occ['TopAbs'].TopAbs_FACE,self.occ)
        for unit in ('MM', 'M', 'INCH'):
            with self.subTest(unit=unit):
                source = self.write_iges(faces, name=unit+'.iges', mode=0, unit=unit)
                model = inspect_model(source)
                self.assertEqual((model.compartment_count,model.face_count),(1,6))
                report = generate_model(model, {}, self.folder/('box_'+unit+'.igs'))
                self.assertAlmostEqual(report['after_import']['volume_mm3'],6e9,delta=1)

    def test_trimmed_curved_surface_and_location(self):
        from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeCylinder
        from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
        from OCC.Core.gp import gp_Trsf, gp_Vec
        solid = BRepPrimAPI_MakeCylinder(1000,3000,math.pi/2).Solid()
        trsf = gp_Trsf()
        trsf.SetTranslation(gp_Vec(2000,5000,7000))
        solid = BRepBuilderAPI_Transform(solid,trsf,False).Shape()
        source = self.write_iges([solid])
        model = inspect_model(source)
        report = generate_model(model, {}, self.folder/'curved.igs')
        before = shape_summary(solid,self.occ)
        self.assertAlmostEqual(report['after_import']['volume_mm3']/before['volume_mm3'],1,places=6)
        for a,b in zip(report['after_import']['bounds_mm'],before['bounds_mm']):
            self.assertAlmostEqual(a,b,delta=0.001)

    def test_open_and_mixed_geometry_rejected(self):
        from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
        solid = BRepPrimAPI_MakeBox(1000,2000,3000).Solid()
        face = shapes_of_type(solid,self.occ['TopAbs'].TopAbs_FACE,self.occ)[0]
        with self.assertRaisesRegex(ValueError,'封闭'):
            inspect_model(self.write_iges([face], 'open.igs', mode=0))
        with self.assertRaisesRegex(ValueError,'混合'):
            inspect_model(self.write_iges([solid,face], 'mixed.igs'))


if __name__ == '__main__':
    unittest.main()
