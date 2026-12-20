"""Regression checks for the last spacing pass. Run using PythonOCC."""
import sys
from pathlib import Path
import unittest

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCC.Core.gp import gp_Pnt
from shapely import build_area,union_all
from shapely.geometry import LineString

root = Path(__file__).resolve().parent
if not (root / "engine_room").is_dir():
    root = root / "engine_room_intranet_20261216_camber"
sys.path.insert(0,str(root))
from engine_room.panel_spacing import adjust_panel, _edge
from engine_room.all_spacing import _wall_components
from engine_room.bay_geometry import small_cells
from engine_room.model import LineRequest, LineSegment


def rectangle(points):
    poly = BRepBuilderAPI_MakePolygon()
    for pt in points:
        poly.Add(gp_Pnt(*pt))
    poly.Close()
    return poly.Wire()


def plate(width=4000, depth=2000, *, wt=False, hole=False):
    def xyz(x,y):
        return (7000,y,x) if wt else (x,y,0)
    maker = BRepBuilderAPI_MakeFace(rectangle([xyz(0,0),xyz(width,0),
                                              xyz(width,depth),xyz(0,depth)]))
    if hole:
        maker.Add(rectangle([xyz(500,950),xyz(500,1050),xyz(1500,1050),xyz(1500,950)]))
    return maker.Face()


def run(face,lines=(),supports=(),*,wt=False,levels=(),stations=None):
    fixed = [(f"B{i}","deck",_edge(*pts),None) for i,pts in enumerate(supports)]
    return adjust_panel("test","watertight" if wt else "deck",face,lines,fixed,
                        stations or {"FR0":0,"FR2":2000,"FR4":4000},("FR0","FR2","FR4"),
                        levels,.002)


def stiffener(name,y,wt=False):
    curve = _edge((7000,y,0),(7000,y,4000)) if wt else _edge((0,y,0),(4000,y,0))
    kind = "compartment_stiffener" if wt else "deck_longitudinal"
    return LineSegment(name,kind,curve,LineRequest(name,kind,"y",y),"test")


class SpacingTest(unittest.TestCase):
    def test_curve_sample_is_not_a_branch(self):
        # One contour and its sub-micron displaced copy. The bend is a
        # sample, not a physical intersection 96 mm from the new profile.
        side = [(1600.,0.),(1644.014,1100.),(1777.,2000.)]
        ref = LineString([(1599.9992,-.0007),(1644.0148,1099.9993),(1777.0008,2000.0007)])
        face = build_area(union_all([LineString(side),
                          LineString([side[-1],(0,2000),(0,0),side[0]])],grid_size=.002))
        lines = {"fill":LineString([(0,1004),(1600+44.014*1004/1100,1004)])}
        count,events = small_cells(face,[ref],lines,{"fill"},.002,{side[1]})
        self.assertEqual((count,events),(2,[]))
        # A real support ending at exactly the sample must still count.
        joint = LineString([(0,1100),side[1]])
        count,events = small_cells(face,[ref,joint],lines,{"fill"},.002,{side[1]})
        self.assertEqual(count,3)
        self.assertTrue(any(e.get("line_id")=="fill" for e in events))

    def test_separate_short_sides_on_same_cell(self):
        lines = []
        for value in (800,1600,2400):
            key = f"Y_ORDINARY_Z-Y+{value}"
            lines.append(LineSegment(key,"compartment_stiffener",
                         _edge((7000,value,0),(7000,value,210)),
                         LineRequest(key,"compartment_stiffener","y",value),"test"))
        result,audit = run(plate(210,3200,wt=True),lines,wt=True)
        self.assertFalse(result)
        self.assertEqual(len(audit["removed"]),3)
        self.assertFalse([i for i in audit["remaining"] if i.get("line_id")])
        self.assertFalse([i for i in audit["issues"] if i.get("reason")=="ambiguous_horizontal"])

    def test_adjacent_ordinary_bays_stay_separate(self):
        _,audit = run(plate(),[stiffener("DL-1",1000)],
                      [((1900,900,0),(2140,900,0))])
        self.assertEqual([r["endpoints_mm"] for r in audit["removed"]],[[[0,1000,0],[4000,1000,0]]])

    def test_opening_and_empty_short_axis(self):
        walls = [((7000,0,500),(7000,2000,500))]
        _,audit = run(plate(wt=True),[],walls,wt=True,levels=(500,501,805))
        self.assertEqual([r["station_id"] for r in audit["rejected"]],["Z501"])
        self.assertEqual([r["station_id"] for r in audit["added"]],["Z805"])

    def test_open_partial_parallel_stops_at_frame(self):
        _,audit = run(plate(),[stiffener("DL-1",1000)],[((1100,1155,0),(1150,1155,0))])
        self.assertEqual([r["endpoints_mm"] for r in audit["removed"]],[[[0,1000,0],[2000,1000,0]]])
        self.assertEqual(len(audit["added"]),1)

    def test_open_parallel_300_is_allowed(self):
        _,audit = run(plate(),[stiffener("DL-1",1000)],[((1000,1300,0),(1500,1300,0))])
        self.assertFalse(audit["removed"])

    def test_wide_strict(self):
        for gap,n in ((999,0),(1000,0),(1000.01,2)):
            _,audit = run(plate(depth=gap))
            self.assertEqual(len(audit["added"]),n)

    def test_opening(self):
        _,audit = run(plate(hole=True))
        self.assertEqual([r["station_id"] for r in audit["added"]],["FR3"])

    def test_cross_wall_cut_only_to_supports(self):
        lines = [stiffener("Y_ORDINARY_Z-1",1000,True),stiffener("Y_MAIN_Z-1",1800,True)]
        traces = [((7000,0,z),(7000,2000,z)) for z in (800,3200)]
        traces.append(((7000,1155,900),(7000,1155,3100)))
        result,audit = run(plate(wt=True),lines,traces,wt=True,levels=(1500,))
        self.assertIn(lines[1],result)
        self.assertEqual([r["endpoints_mm"] for r in audit["removed"]],
                         [[[7000,1000,800],[7000,1000,3200]]])
        self.assertEqual(audit["added"][0]["endpoints_mm"],[[7000,0,1500],[7000,1155,1500]])

    def test_veto_open_strip_and_keep_host(self):
        for d,rejected in ((113,1),(155,1),(300,0)):
            z = 1500 + d
            trace = [((7000,300,z),(7000,600,z))]
            _,audit = run(plate(wt=True),[],trace,wt=True,levels=(1500,))
            self.assertEqual([r["station_id"] for r in audit["rejected"]],["Z1500"]*rejected)
            # The structure at Z=1500+d is itself now a probe. Its uncovered
            # right portion is long enough to fill regardless of the veto.
            self.assertEqual([r["station_id"] for r in audit["added"]],
                             ["Z1500"]*(1-rejected)+[f"Z{z}"])
            self.assertEqual(audit["added"][-1]["endpoints_mm"],[[7000,600,z],[7000,2000,z]])

    def test_fr75_deck_extensions_both_sides(self):
        face = BRepBuilderAPI_MakeFace(rectangle([
            (61480,-25500,22000),(61480,25500,22000),
            (61480,25500,30000),(61480,19300,30150),
            (61480,-19300,30150),(61480,-25500,30000)])).Face()
        levels = [23494.,26950.]
        refs = [(f"deck{i}","deck",_edge((61480,-23650,z),(61480,23650,z)),None)
                for i,z in enumerate(levels)]
        lines,audit = adjust_panel("WT-FR75","watertight",face,(),refs,{},(),(),.002)
        self.assertEqual(audit["fill_levels_mm"],levels)
        self.assertEqual([r["length_mm"] for r in audit["added"]],[1850.]*4)
        self.assertEqual([r["endpoints_mm"] for r in audit["added"]],
                         [[[61480,lo,z],[61480,hi,z]] for z in levels
                          for lo,hi in ((-25500,-23650),(23650,25500))])
        record = dict(host_face_id="WT-FR75",station_id="FR75",lines=[],rules=[])
        regs = _wall_components(lines,record,audit["fill_levels_mm"])
        self.assertEqual(record["rules"][0]["requested_values_mm"],levels)
        self.assertEqual(record["rules"][0]["active_values_mm"],levels)
        self.assertEqual(len(regs),4)
        self.assertTrue(all(s.attributes["direction_axis"]=="y" for s in regs))

    def test_level_provenance_and_covered_segments(self):
        refs = [
            ("level","deck",_edge((7000,0,750),(7000,1000,750)),None),
            ("near","compartment_boundary",_edge((7000,0,750.001),(7000,1000,750.001)),None),
            ("full","deck",_edge((7000,0,1500),(7000,3000,1500)),None),
            ("partial","transverse_frame",_edge((7000,0,2450.625),(7000,1000,2450.625)),None),
            ("room","compartment_boundary",_edge((7000,0,3350),(7000,1000,3350)),None),
        ]
        lines,audit = adjust_panel("Room","room",plate(depth=3000,wt=True),(),refs,{},(),[750.],.002)
        self.assertEqual(audit["fill_levels_mm"],[750.,1500.,2450.625,3350.])
        self.assertEqual(audit["trace_levels"][0]["source_ids"],["level","near"])
        self.assertEqual([s.candidate.position_mm for s in lines],[750.,2450.625,3350.])
        self.assertEqual([r["length_mm"] for r in audit["added"]],[2000.]*3)

    def test_skip_non_horizontal_and_short_gap(self):
        refs = [((7000,0,2000),(7000,1000,2000)),  # Exactly 1000 mm remains.
                ((7000,100,2900),(7000,1400,3000)),  # Camber slope.
                ((7000,100,1000),(7000,100,1500))]  # Longitudinal wall.
        lines,audit = run(plate(wt=True),supports=refs,wt=True)
        self.assertEqual(audit["fill_levels_mm"],[2000.])
        self.assertFalse(lines)

    def test_camber_wing_real_length(self):
        # The slant distance exceeds 1000, even though its Y projection does not.
        dy = 999.9
        drop = 150*dy/6200
        face = BRepBuilderAPI_MakeFace(rectangle([
            (0,19300,30150),(4000,19300,30150),
            (4000,19300+dy,30150-drop),(0,19300+dy,30150-drop)])).Face()
        _,audit = run(face)
        self.assertEqual(audit["axes"],"XS")
        self.assertEqual(len(audit["added"]),2)
        for row in audit["added"]:
            self.assertAlmostEqual(row["length_mm"],(dy*dy+drop*drop)**.5,delta=.002)
            self.assertAlmostEqual(row["endpoints_mm"][1][2],30150-drop,delta=.002)

    def test_veto_new_corner(self):
        _,audit = run(plate(),supports=[((1155,0,0),(1850,2000,0))])
        self.assertIn("FR1",[r["station_id"] for r in audit["rejected"]])
        self.assertEqual(audit["rejected"][0]["conflict"]["kind"],"cell")

    def test_station_on_structure(self):
        _,audit = run(plate(),supports=[((1000,0,0),(1000,2000,0))])
        self.assertEqual([r["station_id"] for r in audit["added"]],["FR3"])

    def test_rule7_shortened(self):
        line = LineSegment("test-R7-1","transverse_reinforcement",_edge((1000,0,0),(1000,2000,0)),
                           LineRequest("a","transverse_reinforcement","x",1000),"test")
        _,audit = run(plate(),[line],[((0,1200,0),(4000,1200,0))])
        self.assertEqual(audit["previous_removed"][0]["endpoints_mm"],[[1000,1200,0],[1000,2000,0]])

    def test_sloped_ordinary_kept(self):
        shape = BRepBuilderAPI_MakeFace(rectangle([(0,0,0),(4000,0,1000),(4000,2000,1000),(0,2000,0)])).Face()
        line = LineSegment("DL-1","deck_longitudinal",_edge((0,100,0),(4000,100,1000)),
                           LineRequest("DL-1","deck_longitudinal","y",100),"test")
        lines,audit = run(shape,[line])
        self.assertIn(line,lines)
        self.assertEqual(audit["axes"],"SY")
        self.assertAlmostEqual(audit["added"][0]["endpoints_mm"][0][2],250)


if __name__ == "__main__":
    unittest.main()

