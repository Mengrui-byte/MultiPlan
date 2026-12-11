from typing import Any, List

from get_z_from_igs import get_bbox, read_iges_shape, require_occ, unique_sorted


class IgsZQuery:
    def __init__(self, igs_path, tol = 1e-7):
        require_occ()

        from OCC.Core.IntCurvesFace import IntCurvesFace_ShapeIntersector
        from OCC.Core.gp import gp_Dir, gp_Lin, gp_Pnt

        self.gp_Dir, self.gp_Lin, self.gp_Pnt = gp_Dir, gp_Lin, gp_Pnt

        shape = read_iges_shape(igs_path)
        self.xmin, self.ymin, zmin, self.xmax, self.ymax, zmax = get_bbox(shape)
        z_span = max(zmax - zmin, 1.0)
        self.z_start = zmin - z_span - 10.0
        self.z_len = zmax + z_span + 10.0 - self.z_start
        self.tol = tol
        self.unique_tol = max(tol * 10.0, 1e-9)
        self.intersector = IntCurvesFace_ShapeIntersector()
        self.intersector.Load(shape, tol)


    def __call__(self, x: float, y: float) -> List[float]:
        if x < self.xmin - self.tol or x > self.xmax + self.tol:
            return []
        if y < self.ymin - self.tol or y > self.ymax + self.tol:
            return []
        

        line = self.gp_Lin(
            self.gp_Pnt(x, y, self.z_start),
            self.gp_Dir(0.0, 0.0, 1.0)
        )

        self.intersector.Perform(line, 0.0, self.z_len)
        values = [
            self.intersector.Pnt(i).Z()
            for i in range(1, self.intersector.NbPnt() + 1)
        ]

        return unique_sorted(values, self.unique_tol)
    

def make_igs_z_query(igs_path: str, tol:float = 1e-7) -> IgsZQuery:
    return IgsZQuery(igs_path, tol)