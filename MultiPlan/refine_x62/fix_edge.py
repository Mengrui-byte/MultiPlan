from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer

from OCC.Core.GCPnts import GCPnts_QuasiUniformAbscissa
from OCC.Core.GeomAdaptor import GeomAdaptor_Curve

from OCC.Core.TopoDS import topods_Edge
from OCC.Core.gp import gp_Pnt


def edges_to_polyline_edges(
        edges,
        segment_length=1.0,
):
    """
    将复杂 edge 拟合为折线 edge 集合

    Parameters
    ----------
    edges : list[TopoDS_Edge]

    segment_length : float
        目标线段长度（越小越精确）

    Returns
    -------
    list[TopoDS_Edge]
    """

    result_edges = []

    for edge in edges:

        # 获取几何曲线
        curve_handle, first, last = BRep_Tool.Curve(edge)

        if curve_handle is None:
            continue

        adaptor = GeomAdaptor_Curve(curve_handle, first, last)

        # 曲线长度
        try:
            length = adaptor.LastParameter() - adaptor.FirstParameter()
        except:
            continue

        # 估计采样点数
        n_points = max(2, int(length / segment_length))

        sampler = GCPnts_QuasiUniformAbscissa(
            adaptor,
            n_points
        )

        if not sampler.IsDone():
            continue

        pts = []

        for i in range(1, sampler.NbPoints() + 1):

            param = sampler.Parameter(i)

            p = adaptor.Value(param)

            pts.append(p)

        # 转为直线 edges
        for i in range(len(pts) - 1):

            p1 = pts[i]
            p2 = pts[i + 1]

            line_edge = BRepBuilderAPI_MakeEdge(p1, p2).Edge()

            result_edges.append(line_edge)

    return result_edges