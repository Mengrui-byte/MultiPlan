"""源数据参数化：约束冲突、左右对称、多个标高、源文件不变与重建结果。"""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import multiplan.cargo.cabin.parametric as param


def add_box(parent, name, ymin, ymax, zmin, zmax):
    comp = ET.SubElement(parent, 'Compartment', name=name, id=name)
    props = ET.SubElement(comp, 'CompartmentProperties')
    ET.SubElement(props, 'CenterOfGravity', coordinates='0 0 0', unit='mm')
    ET.SubElement(props, 'Volume', numericvalue='1', unit='mm3')
    points = [(x,y,z) for z in (zmin,zmax) for y in (ymin,ymax) for x in (0,1000)]
    for index, inds in enumerate(((0,1,3,2),(4,5,7,6),(0,1,5,4),(2,3,7,6),(0,2,6,4),(1,3,7,5))):
        corners = [points[i] for i in inds]
        face = ET.SubElement(comp, 'CompartmentFace', id=f'{name}_{index}')
        surface = ET.SubElement(ET.SubElement(face,'UnboundedGeometry'),'NURBSSurface')
        for axis in ('U','V'):
            ET.SubElement(surface, axis+'_NURBSproperties',degree='1',numCtrlPts='2',numKnots='4')
            ET.SubElement(surface, axis+'knotVector',value='0 0 1 1')
        cp = ET.SubElement(surface,'ControlPtList')
        for i in (0,1,3,2):
            ET.SubElement(cp,'ControlPoint',coordinates=' '.join(map(str,corners[i])),unit='mm')
        curve = ET.SubElement(ET.SubElement(face,'FaceBoundaryCurve'),'NURBS3D')
        ET.SubElement(curve,'NURBSproperties',degree='1',numCtrlPts='5',numKnots='7')
        ET.SubElement(curve,'KnotVector',value='0 0 1 2 3 4 4')
        cp = ET.SubElement(curve,'ControlPtList')
        for point in corners+[corners[0]]:
            ET.SubElement(cp,'ControlPoint',coordinates=' '.join(map(str,point)),unit='mm')


def source_model():
    root = ET.Element('ocxXML')
    for axis, value in (('Y',500),('Z',2300)):
        plane = ET.SubElement(ET.SubElement(root,axis+'RefPlanes'),'RefPlane',id=axis,name=axis+str(value))
        ET.SubElement(plane,'ReferenceLocation',numericvalue=str(value),unit='mm')
    for side, lo, hi in [('P',500,1000),('S',-1000,-500)]:
        add_box(root, side+'lower',lo,hi,0,2300)
        add_box(root, side+'upper',lo,hi,2300,5000)
    return root


class ParameterTests(unittest.TestCase):
    def test_fixed_planes_monotonicity_and_symmetry(self):
        mapping = param.AxisParameters('y', {'planes':[{'from':500,'to':600}], 'symmetric':True},-1000,1000)
        for a,b in ((0,0),(500,600),(-500,-600),(1000,1000),(-1000,-1000),(1200,1200)):
            self.assertAlmostEqual(mapping(a),b)
        for x in range(1000):
            self.assertLess(mapping(x),mapping(x+1))
            self.assertAlmostEqual(mapping(x),-mapping(-x))
        m = param.AxisParameters('z',{'planes':[{'from':2300,'to':2380},{'from':4000,'to':4100}], 'fixed':[3000]},0,5000)
        self.assertEqual(m(3000),3000)
        self.assertEqual(m(4000),4100)

    def test_invalid_parameters_rejected(self):
        for spec in ({'planes':[{'from':500,'to':1001}]},
                     {'planes':[{'from':500,'to':600}],'fixed':[500]},
                     {'planes':[{'from':500,'to':800},{'from':700,'to':600}]},
                     {'planes':[{'from':500,'to':float('nan')}]},
                     {'planes':[{'from':500,'to':True}]},
                     {'unknown':123}):
            with self.subTest(spec=spec), self.assertRaises(ValueError):
                param.AxisParameters('y',spec,-1000,1000)

    def test_source_is_immutable_and_reference_planes_update(self):
        root = source_model()
        before = ET.tostring(root)
        params = {'version':1,'y':{'planes':[{'from':500,'to':600}]},'z':{'planes':[{'from':2300,'to':2380}]}}
        result,_ = param.prepare_source(root,params)
        self.assertEqual(ET.tostring(root),before)
        self.assertEqual(float(result.find('.//YRefPlanes/RefPlane/ReferenceLocation').get('numericvalue')),600)
        self.assertEqual(float(result.find('.//ZRefPlanes/RefPlane/ReferenceLocation').get('numericvalue')),2380)
        self.assertEqual(len(result.findall('.//CompartmentFace')),24)
        with self.assertRaisesRegex(ValueError,'没有'):
            param.prepare_source(root,{'version':1,'z':{'planes':[{'from':1234,'to':1500}]}})
        ET.SubElement(root,'Panel')
        with self.assertRaisesRegex(ValueError,'Panel'):
            param.prepare_source(root,params)

    def test_multi_axis_rebuild_volume_centroid_and_repeatability(self):
        params = {'version':1,'tolerance_mm':0.001,'y':{'planes':[{'from':500,'to':600}], 'symmetric':True},
                  'z':{'planes':[{'from':2300,'to':2380}]}}
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp)/'source.3docx'
            ET.ElementTree(source_model()).write(source)
            original = source.read_bytes()
            outputs = []
            for name in ('first','second'):
                output = Path(tmp)/(name+'.igs')
                report = param.generate(source,params,output)
                self.assertEqual(source.read_bytes(),original)
                self.assertEqual(report['closed_solids'],4)
                self.assertTrue(report['roundtrip_valid'])
                self.assertTrue(report['symmetric_y'])
                self.assertEqual(sum(c['after_import']['faces'] for c in report['compartments']),24)
                for entry, expected in zip(report['compartments'],(952e6,1048e6,952e6,1048e6)):
                    self.assertAlmostEqual(entry['after_import']['volume_mm3'],expected,delta=1)
                xml = ET.parse(output.with_suffix('.3docx'))
                values = xml.findall('.//CompartmentProperties/Volume')
                self.assertAlmostEqual(float(values[0].get('numericvalue')),952e6,delta=1)
                c = xml.find('.//CompartmentProperties/CenterOfGravity')
                self.assertEqual([round(float(v),5) for v in c.get('coordinates').split()],[500,800,1190])
                outputs.append(output.with_suffix('.3docx').read_bytes())
            self.assertEqual(outputs[0],outputs[1])
            sentinel = Path(tmp)/'keep.igs'
            sentinel.write_bytes(b'existing result')
            bad = copy.deepcopy(params)
            bad['z']['planes'][0]['to'] = 6000
            with self.assertRaises(ValueError):
                param.generate(source,bad,sentinel)
            self.assertEqual(sentinel.read_bytes(),b'existing result')
            with self.assertRaisesRegex(ValueError,'覆盖'):
                param.generate(source,params,source.with_suffix('.igs'))

    def test_y_side_is_independent_unless_explicitly_linked(self):
        root = source_model()
        changed, mappings = param.prepare_source(root, {'version':1,'y':{'planes':[{'from':500,'to':600}]}})
        self.assertFalse(mappings['y'].symmetric)
        self.assertEqual(mappings['y'](-500),-500)
        self.assertEqual(mappings['y'](500),600)
        for before, after in zip(root.findall('.//Compartment'),changed.findall('.//Compartment')):
            if before.get('name').startswith('S'):
                self.assertEqual(ET.tostring(before),ET.tostring(after))

    def test_other_level_and_reference_parameters_remain_fixed(self):
        root = ET.Element('ocxXML')
        refs = ET.SubElement(root,'ZRefPlanes')
        for z in (2300,4000,5195,8000):
            ref=ET.SubElement(refs,'RefPlane',id=str(z),name='Z'+str(z))
            ET.SubElement(ref,'ReferenceLocation',numericvalue=str(z),unit='mm')
        for name,lo,hi in [('lower',0,2300),('middle',2300,5195),('upper',5195,8000)]:
            add_box(root,name,0,1000,lo,hi)
        params={'version':1,'z':{'planes':[{'from':2300,'to':2580}]},'tolerance_mm':0.001}
        result,maps=param.prepare_source(root,params)
        self.assertEqual(maps['z'](5195),5195)
        self.assertEqual(maps['z'](4000),4000)
        self.assertEqual(param.source_planes(result,'z')[5195],2)
        self.assertEqual(ET.tostring(root.findall('.//Compartment')[2]),
                         ET.tostring(result.findall('.//Compartment')[2]))
        with tempfile.TemporaryDirectory() as tmp:
            source=Path(tmp)/'input.3docx'
            ET.ElementTree(root).write(source,encoding='utf-8',xml_declaration=True)
            report=param.generate(source,params,Path(tmp)/'result.igs',Path(tmp)/'xml'/'result.ocx')
            self.assertTrue(report['independence_checks']['passed'])
            self.assertTrue(report['ocx_format']['structure_preserved'])
            self.assertTrue((Path(tmp)/'xml'/'result.ocx').is_file())
            self.assertFalse((Path(tmp)/'result.3docx').exists())
            volumes=[c['after_import']['volume_mm3'] for c in report['compartments']]
            for got,want in zip(volumes,[2580e6,2615e6,2805e6]):
                self.assertAlmostEqual(got,want,delta=1)
        params['z']['planes'].append({'from':5195,'to':5295})
        first,_=param.prepare_source(root,params)
        params['z']['planes'][0]['to']=2600
        second,_=param.prepare_source(root,params)
        self.assertEqual(param.source_planes(first,'z')[5295],2)
        self.assertEqual(param.source_planes(second,'z')[5295],2)
        self.assertEqual(param.reference_positions(first,'z')[1],4000)
        self.assertEqual(param.reference_positions(second,'z')[1],4000)


if __name__ == '__main__':
    unittest.main()
