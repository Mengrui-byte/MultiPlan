"""按输入 OCX 的 DOM 模板导出，保留命名空间前缀、节点顺序、注释和处理指令。

只允许变更现有属性值，不允许悄悄增加/删除设计节点、ID 或单位。
此检查验证与源文件的结构兼容性，不替代完整 XSD/第三方 CAD 导入认证。
"""
from __future__ import annotations

import re
from xml.dom import Node, minidom
import xml.etree.ElementTree as ET


def _expanded(node):
    return '{'+node.namespaceURI+'}'+node.localName if node.namespaceURI else node.nodeName


def serialize_ocx(source_data, root):
    document = minidom.parseString(source_data)
    changes = []

    def update(original, changed, path):
        if _expanded(original) != changed.tag:
            raise ValueError(f'OCX 导出节点类型变化：{path}')
        original_attributes = { _expanded(a):a for a in original.attributes.values()
                                if a.namespaceURI != 'http://www.w3.org/2000/xmlns/' }
        if set(original_attributes) != set(changed.attrib):
            raise ValueError(f'OCX 导出属性结构变化：{path}')
        allowed = {'ControlPoint': {'coordinates'}, 'ReferenceLocation': {'numericvalue'},
                   'RefPlane': {'name'}, 'CenterOfGravity': {'coordinates'}, 'Volume': {'numericvalue'}}
        for key, attribute in original_attributes.items():
            value = changed.attrib[key]
            if value != attribute.value:
                local = changed.tag.split('}')[-1]
                if key not in allowed.get(local, set()):
                    raise ValueError(f'OCX 导出禁止修改元数据 {path}/@{attribute.name}')
                changes.append(dict(path=path, attribute=attribute.name, before=attribute.value, after=value))
                attribute.value = value
        children = [n for n in original.childNodes if n.nodeType == Node.ELEMENT_NODE]
        if len(children) != len(changed):
            raise ValueError(f'OCX 导出节点数量变化：{path}')
        for index, (a, b) in enumerate(zip(children, changed)):
            update(a, b, path+'/'+a.nodeName+f'[{index}]')

    update(document.documentElement, root, '/'+document.documentElement.nodeName)
    result = document.toxml(encoding='UTF-8')
    # 原文件使用的 XML 声明保留（源文件与输出均使用 UTF-8）。
    declaration = re.match(br'(?:\xef\xbb\xbf)?(<\?xml[^?]*\?>)', source_data)
    if declaration:
        encoding = re.search(br'encoding\s*=\s*[\'"]([^\'"]+)', declaration.group(1), re.I)
        if encoding and encoding.group(1).lower().replace(b'-', b'') not in (b'utf8', b'ascii', b'usascii'):
            raise ValueError('当前 OCX 导出仅支持 UTF-8/ASCII 输入')
        # ASCII 声明与非 ASCII 属性值冲突时使用 UTF-8，XML 结构保持一致。
        header = declaration.group(1) if not encoding or b'utf' in encoding.group(1).lower() else b'<?xml version="1.0" encoding="UTF-8"?>'
        result = re.sub(br'^<\?xml[^?]*\?>', lambda _:header+b'\n', result, count=1)
    reparsed = ET.fromstring(result)
    expected, actual = list(root.iter()), list(reparsed.iter())
    if len(expected) != len(actual) or any(a.tag != b.tag or a.attrib != b.attrib
                                          or (a.text or '').strip() != (b.text or '').strip()
                                          for a,b in zip(expected,actual)):
        raise ValueError('OCX 导出回读与目标结构不一致')
    namespaces = {a.name:a.value for element in document.getElementsByTagName('*')
                  for a in element.attributes.values()
                  if a.namespaceURI == 'http://www.w3.org/2000/xmlns/'}
    report = dict(root_name=document.documentElement.nodeName,
                  schema_version=root.get('schemaVersion'), namespaces=namespaces,
                  structure_preserved=True, ids_units_and_metadata_preserved=True,
                  changed_attributes=len(changes))
    document.unlink()
    return result, report
