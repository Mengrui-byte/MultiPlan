"""将 IGES 舱室几何转换为本项目支持的 OCX NURBS 数据；不推断设计元数据。"""
from __future__ import annotations

import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import uuid

import multiplan.cargo.cabin.ocx_to_iges as ocx
from multiplan.cargo.cabin.level_move import check_roundtrip, model_tolerance, shapes_of_type


OCX_NAMESPACE = 'https://3docx.org/fileadmin//ocx_schema//V310//OCX_Schema.xsd'
UNITS_NAMESPACE = 'urn:oasis:names:tc:unitsml:schema:xsd:UnitsMLSchema_lite-0.9.18'


def _ocx_document(geometry, source_hash):
    """按已有 OCX 的命名空间和 Vessel/Arrangement 层级组织几何子集。

    仅生成单位定义与可追溯的几何编号，不虚构船名、材料、用途或参考平面。
    """
    root = ET.Element('ocxXML', schemaVersion='3.1.0')
    vessel = ET.SubElement(root, 'Vessel', id='iges_vessel')
    vessel.append(geometry.find('DistanceTolerance'))
    arrangement = ET.SubElement(vessel, 'Arrangement', id='iges_arrangement')
    arrangement.extend(geometry.findall('Compartment'))
    for node in root.iter():
        node.tag = '{'+OCX_NAMESPACE+'}'+node.tag
        if node.get('id'):
            node.set('{'+OCX_NAMESPACE+'}GUIDRef', str(uuid.uuid5(uuid.NAMESPACE_URL, source_hash+':'+node.get('id'))))
        if node.get('unit') in ('mm', 'mm3'):
            node.set('unit', 'U'+node.get('unit'))
    units = ET.SubElement(root, '{'+UNITS_NAMESPACE+'}UnitsML')
    unit_set = ET.SubElement(units, '{'+UNITS_NAMESPACE+'}UnitSet')
    dimensions = ET.SubElement(units, '{'+UNITS_NAMESPACE+'}DimensionSet')
    for power, identifier, name in ((1, 'Umm', 'millimeter'), (3, 'Umm3', 'cubic millimeter')):
        dimension = 'D_L' if power == 1 else 'D_L3'
        unit = ET.SubElement(unit_set, '{'+UNITS_NAMESPACE+'}Unit',
                             {'{http://www.w3.org/XML/1998/namespace}id':identifier, 'dimensionURL':dimension})
        ET.SubElement(unit, '{'+UNITS_NAMESPACE+'}UnitName',
                      {'{http://www.w3.org/XML/1998/namespace}lang':'en-us'}).text = name
        ET.SubElement(unit, '{'+UNITS_NAMESPACE+'}UnitSymbol', type='mm' if power == 1 else 'mm3')
        roots = ET.SubElement(unit, '{'+UNITS_NAMESPACE+'}RootUnits')
        ET.SubElement(roots, '{'+UNITS_NAMESPACE+'}EnumeratedRootUnit', unit='meter', prefix='m', powerNumerator=str(power))
        dim = ET.SubElement(dimensions, '{'+UNITS_NAMESPACE+'}Dimension',
                            {'{http://www.w3.org/XML/1998/namespace}id':dimension})
        ET.SubElement(dim, '{'+UNITS_NAMESPACE+'}Length', symbol='L', powerNumerator=str(power))
    ET.register_namespace('ocx', OCX_NAMESPACE)
    ET.register_namespace('units', UNITS_NAMESPACE)
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def _numbers(values):
    return ' '.join(format(v, '.17g') for v in values)


def _knots(parent, props, name, degree, count, knots, multiplicities):
    expanded = [k for k, m in zip(knots, multiplicities) for _ in range(m)]
    ET.SubElement(parent, props, degree=str(degree), numCtrlPts=str(count), numKnots=str(len(expanded)))
    ET.SubElement(parent, name, value=_numbers(expanded))


def _point(parent, point, weight):
    ET.SubElement(parent, 'ControlPoint', coordinates=_numbers(point.Coord()),
                  weight=format(weight, '.17g'), unit='mm')


def _face_xml(face, parent, identifier, occ, tolerance):
    from OCC.Core.BRepTools import BRepTools_WireExplorer, breptools
    from OCC.Core.Geom import Geom_BSplineSurface, Geom_RectangularTrimmedSurface, Geom_TrimmedCurve
    from OCC.Core.GeomConvert import geomconvert, GeomConvert_CompCurveToBSplineCurve

    face = occ['TopoDS'].topods.Face(face)
    outer = breptools.OuterWire(face)
    if outer.IsNull():
        raise ValueError(f'{identifier} 缺少外轮廓')
    wires = [outer, *(w for w in shapes_of_type(face, occ['TopAbs'].TopAbs_WIRE, occ)
                      if not w.IsSame(outer))]
    # BRep_Tool 返回应用了 Location 的几何，保留导入实例的实际空间位置。
    surface = occ['BRep'].BRep_Tool.Surface(face)
    if surface.IsKind('Geom_BSplineSurface'):
        surface = Geom_BSplineSurface.DownCast(surface.Copy())
    else:
        limits = breptools.UVBounds(face)
        surface = geomconvert.SurfaceToBSplineSurface(Geom_RectangularTrimmedSurface(surface, *limits))
    if surface.IsUPeriodic():
        surface.SetUNotPeriodic()
    if surface.IsVPeriodic():
        surface.SetVNotPeriodic()

    node = ET.SubElement(parent, 'CompartmentFace', id=identifier)
    surf = ET.SubElement(ET.SubElement(node, 'UnboundedGeometry'), 'NURBSSurface')
    for axis in ('U', 'V'):
        n = getattr(surface, 'Nb'+axis+'Knots')()
        _knots(surf, axis+'_NURBSproperties', axis+'knotVector', getattr(surface, axis+'Degree')(),
               getattr(surface, 'Nb'+axis+'Poles')(),
               [getattr(surface, axis+'Knot')(i) for i in range(1, n+1)],
               [getattr(surface, axis+'Multiplicity')(i) for i in range(1, n+1)])
    controls = ET.SubElement(surf, 'ControlPtList')
    for v in range(1, surface.NbVPoles()+1):
        for u in range(1, surface.NbUPoles()+1):
            _point(controls, surface.Pole(u, v), surface.Weight(u, v))
    boundaries = ET.SubElement(node, 'FaceBoundaryCurve', igesExplicitLoops='true')
    for wire in wires:
        join = None
        explorer = BRepTools_WireExplorer(occ['TopoDS'].topods.Wire(wire), face)
        visited = 0
        while explorer.More():
            edge = explorer.Current()
            visited += 1
            if occ['BRep'].BRep_Tool.Degenerated(edge):
                raise ValueError(f'{identifier} 含退化边，当前舱室转换尚不支持')
            curve, first, last = occ['BRep'].BRep_Tool.Curve(edge)
            if curve is None:
                raise ValueError(f'{identifier} 缺少三维边界曲线')
            segment = geomconvert.CurveToBSplineCurve(Geom_TrimmedCurve(curve, first, last))
            if edge.Orientation() == occ['TopAbs'].TopAbs_REVERSED:
                segment.Reverse()
            if join is None:
                join = GeomConvert_CompCurveToBSplineCurve(segment)
            elif not join.Add(segment, tolerance, True, True, segment.Degree()):
                raise ValueError(f'{identifier} 的边界曲线不能连续连接')
            explorer.Next()
        if join is None or visited != len(shapes_of_type(wire, occ['TopAbs'].TopAbs_EDGE, occ)):
            raise ValueError(f'{identifier} 的边界线框不完整')
        curve = join.BSplineCurve()
        if curve.IsPeriodic():
            curve.SetNotPeriodic()
        boundary = ET.SubElement(boundaries, 'NURBS3D')
        _knots(boundary, 'NURBSproperties', 'KnotVector', curve.Degree(), curve.NbPoles(),
               [curve.Knot(i) for i in range(1, curve.NbKnots()+1)],
               [curve.Multiplicity(i) for i in range(1, curve.NbKnots()+1)])
        controls = ET.SubElement(boundary, 'ControlPtList')
        for i in range(1, curve.NbPoles()+1):
            _point(controls, curve.Pole(i), curve.Weight(i))
    return node


def _read_compartments(source, occ, tolerance):
    reader = occ['IGESControl'].IGESControl_Reader()
    if reader.ReadFile(str(source)) != occ['IFSelect'].IFSelect_RetDone:
        raise ValueError('IGES 读取失败，请检查文件内容')
    reader.TransferRoots()
    model = reader.OneShape()
    if model.IsNull():
        raise ValueError('IGES 没有可读取的几何')
    loose_edges = occ['TopExp'].TopExp_Explorer(model, occ['TopAbs'].TopAbs_EDGE, occ['TopAbs'].TopAbs_FACE)
    loose_vertices = occ['TopExp'].TopExp_Explorer(model, occ['TopAbs'].TopAbs_VERTEX, occ['TopAbs'].TopAbs_EDGE)
    if loose_edges.More() or loose_vertices.More():
        raise ValueError('IGES 含独立线框或点，请只导出完整舱室曲面/实体')
    solids = shapes_of_type(model, occ['TopAbs'].TopAbs_SOLID, occ)
    faces = shapes_of_type(model, occ['TopAbs'].TopAbs_FACE, occ)
    if not faces:
        raise ValueError('IGES 没有舱室曲面；不支持仅含线框的文件')
    if solids:
        if len(faces) != sum(len(shapes_of_type(s, occ['TopAbs'].TopAbs_FACE, occ)) for s in solids):
            raise ValueError('IGES 混合了实体和独立曲面，请按完整舱室导出')
    else:
        # 曲面型 IGES 也可导入：只接受能无歧义缝合成封闭舱室的曲面集合。
        sewing = occ['BRepBuilderAPI'].BRepBuilderAPI_Sewing(tolerance)
        for face in faces:
            sewing.Add(face)
        sewing.Perform()
        if sewing.NbFreeEdges() or sewing.NbMultipleEdges():
            raise ValueError('IGES 曲面无法组成封闭舱室（存在开口或非流形共边），请导出封闭实体')
        shells = shapes_of_type(sewing.SewedShape(), occ['TopAbs'].TopAbs_SHELL, occ)
        if sum(len(shapes_of_type(s, occ['TopAbs'].TopAbs_FACE, occ)) for s in shells) != len(faces):
            raise ValueError('IGES 缝合后曲面数量发生变化，拒绝丢弃曲面')
        solids = [ocx.closed_solid(shapes_of_type(s, occ['TopAbs'].TopAbs_FACE, occ), occ,
                                   tolerance, repair=True) for s in shells]
    for i, solid in enumerate(solids, 1):
        shells = shapes_of_type(solid, occ['TopAbs'].TopAbs_SHELL, occ)
        summary = ocx.shape_summary(solid, occ)
        if len(shells) != 1 or not shells[0].Closed() or not summary['valid'] or summary['volume_mm3'] <= 0:
            raise ValueError(f'IGES 第 {i} 个舱室不是有效的单壳封闭实体')
    return solids


def import_iges(source: str | Path) -> tuple[bytes, dict]:
    """返回经过原值重建校验的 OCX 几何数据与导入诊断；坐标单位为 mm。"""
    source = Path(source)
    occ = ocx.load_occ()
    tolerance = 0.001
    solids = _read_compartments(source, occ, tolerance)
    root = ET.Element('ocxXML')
    ET.SubElement(root, 'DistanceTolerance', numericvalue=str(tolerance), unit='mm')
    checks = []
    for index, solid in enumerate(solids, 1):
        comp = ET.SubElement(root, 'Compartment', id=f'iges_compartment_{index}', name=f'IGES 舱室 {index}')
        before = ocx.shape_summary(solid, occ)
        props = ET.SubElement(comp, 'CompartmentProperties')
        ET.SubElement(props, 'CenterOfGravity', coordinates=_numbers(before['center_of_mass_mm']), unit='mm')
        ET.SubElement(props, 'Volume', numericvalue=format(before['volume_mm3'], '.17g'), unit='mm3')
        # 保留源几何已有的接缝容差，但不据此放宽转换误差限值。
        connection = max(tolerance, model_tolerance(solid, occ))
        rebuilt = []
        for j, face in enumerate(shapes_of_type(solid, occ['TopAbs'].TopAbs_FACE, occ), 1):
            node = _face_xml(face, comp, f'iges_{index}_face_{j}', occ, connection)
            try:
                rebuilt.append(ocx.build_face(node, occ, connection))
            except ValueError as exc:
                raise ValueError(f"IGES 第 {index} 个舱室第 {j} 个面：{exc}") from exc
        rebuilt = ocx.closed_solid(rebuilt, occ, connection, repair=True)
        after = ocx.shape_summary(rebuilt, occ)
        checks.append(check_roundtrip(before, after, 1.0, 0.001))
    # 不把源文件最差的接缝容差传播为全模型的交换误差限值。
    root.find('DistanceTolerance').set('numericvalue', '1')
    data = _ocx_document(root, hashlib.sha256(source.read_bytes()).hexdigest())
    return data, {'format': 'iges', 'geometry_only': True, 'compartments': len(solids),
                  'baseline_checks': checks, 'normalized_ocx_sha256': hashlib.sha256(data).hexdigest(),
                  'ocx_namespace': OCX_NAMESPACE, 'ocx_profile': 'compartment_geometry_subset',
                  'generation_tolerance_mm': 1.0,
                  'source_max_connection_tolerance_mm': max(model_tolerance(s, occ) for s in solids),
                  'metadata': 'IGES 几何转换；舱室/面编号重新生成，不含原 OCX 设计元数据'}


def deform_iges_faces(source, output, mappings):
    """Rebuild each trimmed water tank face from mapped NURBS control points."""
    from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
    from OCC.Core.BRepLib import breplib
    from OCC.Core.BRepTools import BRepTools_WireExplorer, breptools
    from OCC.Core.Geom import Geom_BSplineSurface
    from OCC.Core.GeomAbs import GeomAbs_Plane
    from OCC.Core.TopTools import TopTools_IndexedMapOfShape

    occ = ocx.load_occ()
    reader = occ['IGESControl'].IGESControl_Reader()
    if reader.ReadFile(str(source)) != occ['IFSelect'].IFSelect_RetDone:
        raise ValueError(f'无法读取 0.15 水舱 IGES：{source}')
    reader.TransferRoots()
    kinds = occ['TopAbs']
    faces = shapes_of_type(reader.OneShape(), kinds.TopAbs_FACE, occ)
    if not faces:
        raise ValueError('0.15 水舱 IGES 没有曲面')

    builder = occ['BRepBuilderAPI']
    topo = occ['TopoDS'].topods
    tool = occ['BRep'].BRep_Tool
    writer = occ['IGESControl'].IGESControl_Writer('MM', 0)
    # 源 0.15 水舱是由少量大面拼出的曲面集合（H2873 为 1140 个面、2 次贴合），
    # 相邻面共用的顶点只在源几何容差内重合（实测最大 ~5.5e-4 mm）。
    # 这些贴合残差在源模型中原样存在，不是控制网变形引入的误差；因此约束点的
    # 合并窗口必须取“源顶点容差 + 输出容差”，否则只需改变一个平面就会被误判为
    # 重建失败。这里用全局源顶点容差统计，避免逐面计算时互相漂移。
    source_limit = 0.0
    seen_vertices = set()
    for shape in faces:
        for vertex in shapes_of_type(topo.Face(shape), kinds.TopAbs_VERTEX, occ):
            point = tool.Pnt(vertex)
            key = (round(point.X(), 6), round(point.Y(), 6), round(point.Z(), 6))
            if key in seen_vertices:
                continue
            seen_vertices.add(key)
            source_limit = max(source_limit, tool.Tolerance(vertex))

    moved_planes = {}
    for number, shape in enumerate(faces, 1):
        original = topo.Face(shape)
        adaptor = BRepAdaptor_Surface(original)
        x_plane = (adaptor.GetType() == GeomAbs_Plane
                   and abs(adaptor.Plane().Axis().Direction().X()) > 1 - 1e-10)
        converted = builder.BRepBuilderAPI_NurbsConvert(original, True)
        face = topo.Face(converted.Shape())
        face.Orientation(kinds.TopAbs_FORWARD)
        surface = Geom_BSplineSurface.DownCast(tool.Surface(face).Copy())
        for u in range(1, surface.NbUPoles() + 1):
            for v in range(1, surface.NbVPoles() + 1):
                pole = surface.Pole(u, v)
                for axis, mapping in mappings.items():
                    index = 'xyz'.index(axis) + 1
                    coord = pole.Coord(index)
                    mapped = mapping(coord)
                    if abs(mapped - coord) > 1e-9:
                        moved_planes[(axis, round(coord, 6))] = mapped
                    pole.SetCoord(index, mapped)
                surface.SetPole(u, v, pole)

        outer = breptools.OuterWire(face)
        wires = [outer, *(topo.Wire(w) for w in shapes_of_type(face, kinds.TopAbs_WIRE, occ)
                          if not w.IsSame(outer))]
        rebuilt = []
        # Build the same topology on the new surface. Adjacent edges must share
        # vertices; the shared point is always re-evaluated on the new surface, so
        # the only gap that can appear is the (unchanged) source fit residual.
        # A pair of endpoints is merged when they fall inside the larger of the two
        # source vertex tolerances, which is the window IGES already accepted.
        source_vertices = TopTools_IndexedMapOfShape()
        vertices = []
        topology = occ['BRep'].BRep_Builder()
        gap_limit = max(model_tolerance(face, occ), 0.001) + source_limit

        def find_vertex(point, tolerance):
            for stored_point, stored_tolerance, vertex in vertices:
                if point.Distance(stored_point) <= max(tolerance, stored_tolerance):
                    return vertex
            return None

        for wire in wires:
            new_wire = occ['TopoDS'].TopoDS_Wire()
            topology.MakeWire(new_wire)
            explorer = BRepTools_WireExplorer(wire, face)
            while explorer.More():
                edge = explorer.Current()
                curve, first, last = tool.CurveOnSurface(edge, face)
                forward = topo.Edge(edge.Oriented(kinds.TopAbs_FORWARD))
                endpoints = (
                    occ['TopExp'].topexp.FirstVertex(forward),
                    occ['TopExp'].topexp.LastVertex(forward),
                )
                new_vertices = []
                for source_vertex, parameter in zip(endpoints, (first, last)):
                    uv = curve.Value(parameter)
                    point = surface.Value(uv.X(), uv.Y())
                    source_vertices.Add(source_vertex)
                    tolerance = tool.Tolerance(source_vertex)
                    vertex = find_vertex(point, tolerance)
                    if vertex is None:
                        vertex = builder.BRepBuilderAPI_MakeVertex(point).Vertex()
                        topology.UpdateVertex(vertex, max(tolerance, 0.001))
                        vertices.append((point, tolerance, vertex))
                    gap = point.Distance(tool.Pnt(vertex))
                    if gap > gap_limit:
                        raise ValueError(
                            f'0.15 水舱第 {number} 个面的边界接点偏差 {gap:g} mm，'
                            f'超过源模型容差 {gap_limit:g} mm'
                            f'（源顶点容差 {source_limit:g} mm + 输出容差 0.001 mm）')
                    new_vertices.append(vertex)
                edge_maker = builder.BRepBuilderAPI_MakeEdge(
                    curve, surface, *new_vertices, first, last)
                if not edge_maker.IsDone():
                    raise ValueError(f'0.15 水舱第 {number} 个面的边界重建失败')
                new_edge = edge_maker.Edge()
                new_edge.Orientation(edge.Orientation())
                topology.Add(new_wire, new_edge)
                explorer.Next()
            edge_count = len(shapes_of_type(wire, kinds.TopAbs_EDGE, occ))
            if len(shapes_of_type(new_wire, kinds.TopAbs_EDGE, occ)) != edge_count:
                raise ValueError(f'0.15 水舱第 {number} 个面的裁剪边未完整保留')
            new_wire.Closed(wire.Closed())
            rebuilt.append(new_wire)
        maker = builder.BRepBuilderAPI_MakeFace(surface, rebuilt[0], True)
        for hole in rebuilt[1:]:
            maker.Add(hole)
        result = maker.Face()
        breplib.BuildCurves3d(result)
        if x_plane:
            planar = builder.BRepBuilderAPI_MakeFace(rebuilt[0], True)
            if not planar.IsDone():
                raise ValueError(f'0.15 水舱第 {number} 个 X 向平面重建失败')
            for hole in rebuilt[1:]:
                planar.Add(hole)
            result = planar.Face()
        result.Orientation(original.Orientation())
        if not writer.AddShape(result):
            raise ValueError(f'0.15 水舱第 {number} 个面无法加入 IGES')
    if not writer.Write(str(output)):
        raise ValueError(f'无法导出 0.15 水舱 IGES：{output}')
    if moved_planes:
        # 只有控制坐标落在映射节点（平面）上才算“平面联动”，其余是节点之间的
        # 插值过渡点，不能逐个列出。
        nodes = {(axis, round(old, 6)): new for axis, mapping in mappings.items()
                 for old, new in mapping.knots if abs(old - new) > 1e-9}
        hits = {key: new for key, new in moved_planes.items() if key in nodes}
        detail = '，'.join(f'{axis}={old:g}→{new:g}' for (axis, old), new in sorted(hits.items()))
        print(f'0.15 水舱已按舱室坐标联动：{detail or "无平面级位移（仅为过渡点插值）"}'
              f'（源顶点最大容差 {source_limit:g} mm）', flush=True)
