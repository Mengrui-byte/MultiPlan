"""OCX 导出保持原 XML 命名空间、结构、单位、元数据和批注。"""
import unittest
import xml.etree.ElementTree as ET

from multiplan.cargo.cabin.ocx_export import serialize_ocx

SOURCE = b'''<?xml version='1.0' encoding='UTF-8'?>
<?ship keep-this?>
<ocx:ocxXML xmlns:ocx="urn:test:ocx" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" schemaVersion="3.1.0" xsi:schemaLocation="urn:test:ocx model.xsd">
  <!-- original note -->
  <ocx:Header name="A &amp; B" author="Original"/>
  <ocx:Compartment id="C1" ocx:GUIDRef="GUID1"><ocx:ControlPoint coordinates="0 0 2.3" unit="Um" weight="1"/></ocx:Compartment>
  <UnitsML xmlns="urn:test:units"><Unit xml:id="Um"><UnitName>meter</UnitName></Unit></UnitsML>
</ocx:ocxXML>'''


class ExportTests(unittest.TestCase):
    def test_preserve_format_and_metadata(self):
        root=ET.fromstring(SOURCE)
        root.find('.//{*}ControlPoint').set('coordinates','0 0 2.38')
        output,report=serialize_ocx(SOURCE,root)
        self.assertTrue(output.startswith(b"<?xml version='1.0' encoding='UTF-8'?>"))
        self.assertIn(b'<ocx:ocxXML',output)
        self.assertNotIn(b'ns0:',output)
        self.assertIn(b'<?ship keep-this?>',output)
        self.assertIn(b'<!-- original note -->',output)
        self.assertIn(b'<UnitsML xmlns="urn:test:units">',output)
        self.assertEqual(report['schema_version'],'3.1.0')
        self.assertEqual(report['changed_attributes'],1)
        self.assertTrue(report['ids_units_and_metadata_preserved'])
        self.assertEqual(ET.fromstring(output).find('.//{*}ControlPoint').get('coordinates'),'0 0 2.38')

    def test_reject_structural_and_metadata_changes(self):
        for key,value in [('id','C2'),('{urn:test:ocx}GUIDRef','other')]:
            root=ET.fromstring(SOURCE)
            root.find('.//{*}Compartment').set(key,value)
            with self.assertRaisesRegex(ValueError,'禁止修改'):
                serialize_ocx(SOURCE,root)
        root=ET.fromstring(SOURCE)
        root.find('.//{*}ControlPoint').set('unit','mm')
        with self.assertRaisesRegex(ValueError,'禁止修改'):
            serialize_ocx(SOURCE,root)
        root=ET.fromstring(SOURCE)
        ET.SubElement(root,'new')
        with self.assertRaisesRegex(ValueError,'节点数量'):
            serialize_ocx(SOURCE,root)


if __name__=='__main__':
    unittest.main()
