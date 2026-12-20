"""Find finite, source-linked supports on the face a profile is built on."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCC.Core.Precision import precision
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCC.Core.TopoDS import TopoDS_Edge, TopoDS_Face
from OCC.Core.TopTools import TopTools_ListOfShape
from OCC.Core.gp import gp_Pln

from jicang.platform_compartment_linesV2 import (
    _coplanar_wall_boundary,
    bounding_box,
    edge_length,
    planar_surface,
    unique_subshapes,
)


SupportTrace = tuple[str, str, TopoDS_Edge, Bnd_Box]


@dataclass(frozen=True)
class _SupportFace:
    id: str
    kind: str
    face: TopoDS_Face
    bounds: Bnd_Box
    plane: gp_Pln | None


def _make_support(support_id, kind, face, tolerance):
    return _SupportFace(support_id, kind, face, bounding_box(face, tolerance),
                        planar_surface(face, precision.Confusion()))


def _section_edges(host, support, tolerance):
    section = BRepAlgoAPI_Section(host, support, False)
    section.SetNonDestructive(True)
    section.SetFuzzyValue(tolerance)
    section.Approximation(False)
    section.Build()
    if not section.IsDone() or section.HasErrors():
        raise RuntimeError("有限面求交失败。")
    return unique_subshapes(section.Shape(), TopAbs_EDGE)


def _has_shared_area(host, support, tolerance):
    arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    arguments.Append(host)
    tools.Append(support)
    common = BRepAlgoAPI_Common()
    common.SetArguments(arguments)
    common.SetTools(tools)
    common.SetNonDestructive(True)
    common.SetFuzzyValue(tolerance)
    common.Build()
    if not common.IsDone() or common.HasErrors():
        raise RuntimeError("曲面公共区域计算失败。")
    return bool(unique_subshapes(common.Shape(), TopAbs_FACE))


class ProfileSupports:
    """Cache support faces and preserve their source IDs on all returned edges."""

    def __init__(self, compartment_sources, strong_faces, tolerance):
        if not isfinite(tolerance) or tolerance <= 0:
            raise ValueError("型材支撑交线容差必须是有限正数。")
        self.tolerance = tolerance
        self.compartments = tuple(
            _make_support(f"{source.stem}-FACE-{index:03d}", "compartment_boundary", face, tolerance)
            for source, shape in compartment_sources
            for index, face in enumerate(unique_subshapes(shape, TopAbs_FACE), 1)
        )
        self.structures = tuple(
            _make_support(support_id, kind, face, tolerance)
            for support_id, kind, shape in strong_faces
            for face in unique_subshapes(shape, TopAbs_FACE)
        )

    def compartment_traces(self, host_face, host_id) -> tuple[SupportTrace, ...]:
        return self._for_host(host_face, host_id, self.compartments)

    def structural_traces(self, host_face, host_id) -> tuple[SupportTrace, ...]:
        return self._for_host(host_face, host_id, self.structures)

    def _for_host(self, host_face, host_id, supports) -> tuple[SupportTrace, ...]:
        """Intersect support faces with the finite host, including its openings."""
        tolerance = self.tolerance
        host_box = bounding_box(host_face, tolerance)
        host_plane = planar_surface(host_face, precision.Confusion())
        result = []
        for support in supports:
            if support.id == host_id or support.face.IsSame(host_face) or host_box.IsOut(support.bounds):
                continue
            try:
                edges = self._traces(host_face, host_plane, support)
            except RuntimeError as error:
                raise RuntimeError(f"{host_id} 与 {support.id} 的型材支撑交线失败：{error}") from error
            result.extend(
                (support.id, support.kind, edge, bounding_box(edge, tolerance))
                for edge in edges
                if not BRep_Tool.Degenerated(edge) and edge_length(edge) > tolerance
            )
        return tuple(result)

    def _traces(self, host, host_plane, support):
        if host_plane is not None and support.plane is not None:
            if not host_plane.Axis().Direction().IsParallel(support.plane.Axis().Direction(), 1e-10):
                return _section_edges(host, support.face, self.tolerance)
            if host_plane.Distance(support.plane.Location()) > precision.Confusion():
                return ()
        elif not _has_shared_area(host, support.face, precision.Confusion()):
            return _section_edges(host, support.face, self.tolerance)
        if support.kind != "compartment_boundary":
            return ()
        # Common between faces would also return artificial edges from the
        # host perimeter or its cutouts. Only source edges can be supports.
        return _coplanar_wall_boundary(support.face, host, self.tolerance)
