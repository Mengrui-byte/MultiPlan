"""Metric plate coordinates. U follows the adjustable run, V follows new stiffeners."""
from dataclasses import dataclass
from math import hypot

from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GCPnts import GCPnts_QuasiUniformDeflection
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.TopAbs import TopAbs_EDGE
from jicang.platform_compartment_linesV2 import planar_surface, unique_subshapes
from shapely import build_area, get_parts, set_precision, union_all
from shapely.geometry import LineString

from .bay_geometry import merge_spans


@dataclass(frozen=True)
class Basis:
    axes: str
    origin: tuple
    u: tuple
    v: tuple

    def uv(self, p):
        d = tuple(a-b for a,b in zip(p, self.origin))
        return sum(a*b for a,b in zip(d,self.u)), sum(a*b for a,b in zip(d,self.v))

    def xyz(self, u, v):
        return [p + u*a + v*b for p,a,b in zip(self.origin, self.u, self.v)]

    def coord(self, pos):
        # A sloping bottom is parameterised by true distance along the plate.
        return (pos-self.origin[2])/self.u[2] if self.axes == "ZY" else (pos-self.origin[0])/self.u[0]

    def trace(self, edge, tol):
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() == GeomAbs_Line:
            points = [curve.Value(t) for t in (curve.FirstParameter(), curve.LastParameter())]
        else:
            samples = GCPnts_QuasiUniformDeflection(curve, tol)
            if not samples.IsDone() or samples.NbPoints() < 2:
                raise ValueError("无法在板面上离散曲线。")
            points = [samples.Value(i) for i in range(1, samples.NbPoints()+1)]
        return LineString([self.uv(p.Coord()) for p in points]).simplify(tol*.25)


def basis_for(face, tol):
    plane = planar_surface(face, tol)
    if plane is None:
        return None
    x,y,z = plane.Location().Coord()
    a,b,c = plane.Axis().Direction().Coord()
    ex,ey,ez = (1.,0.,0.), (0.,1.,0.), (0.,0.,1.)
    if hypot(b,c) < 1e-10:
        return Basis("ZY", (x,0.,0.), ez, ey)
    if hypot(a,c) < 1e-10:
        return Basis("XZ", (0.,y,0.), ex, ez)
    if hypot(a,b) < 1e-10:
        return Basis("XY", (0.,0.,z), ex, ey)
    if abs(b) < 1e-10:
        return Basis("SY", (x,0.,z), (abs(c),0.,-a if c>0 else a), ey)
    if abs(a) < 1e-10:
        return Basis("XS", (0.,y,z), ex, (0.,abs(c),-b if c>0 else b))
    return None


def network(basis, face, traces, tol):
    outline = [basis.trace(edge,tol) for edge in unique_subshapes(face, TopAbs_EDGE)
               if not BRep_Tool.Degenerated(edge)]
    plate = build_area(union_all(outline, grid_size=tol))
    if plate.is_empty or not plate.is_valid:
        raise ValueError("板面轮廓未闭合。")
    fixed, references, grouped = [], [], {}
    for sid, kind, edge, _ in traces:
        path = basis.trace(edge,tol)
        if path.length <= tol:
            continue
        key = set_precision(path,tol).normalize().wkb
        if key not in grouped:
            grouped[key] = (path,kind,set())
        grouped[key][2].add(sid)
    for path,kind,sources in grouped.values():
        pts = [basis.xyz(*p) for p in path.coords]
        record = dict(source_ids=sorted(sources),kind=kind,endpoints_mm=[pts[0],pts[-1]])
        if len(pts)>2:
            record["points_mm"] = pts
        references.append(record)
        fixed.append(path)
    samples = {p for path in [*outline,*fixed] for p in list(set_precision(path,tol).coords)[1:-1]}
    return plate, outline, fixed, references, samples


def intervals(plate, u, tol):
    _,lo,_,hi = plate.bounds
    probe = LineString([(u,lo-1.),(u,hi+1.)])
    return merge_spans((part.bounds[1::2] for part in get_parts(plate.intersection(probe))
                        if not part.is_empty),tol)


def exchange(path):
    return LineString([(v,u) for u,v in path.coords])


def segments(paths, tol):
    """Extract straight pieces as parallel references, including portions of a wire."""
    for path in paths:
        if len(path.coords) == 2:
            yield path
        else:
            for a,b in zip(path.coords,list(path.coords)[1:]):
                if abs(a[1]-b[1]) <= tol and abs(a[0]-b[0]) > tol:
                    yield LineString([a,b])

