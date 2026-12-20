"""FR limits must affect the deck passed to openings, without changing the template."""

import unittest

from OCC.Core.BRep import BRep_Builder
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.BRepTools import breptools
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopExp import topexp
from OCC.Core.gp import gp_Pnt

from engine_room.deck_boundary import DeckBoundaryTrimmer, _point_on_panel
from engine_room.geometry import build_base_deck, compound, cut_deck_panels, inner_wires
from engine_room.model import DeckBoundarySettings, DeckCase
from engine_room.profile_segmentation import trim_overlay_overrun
from jicang.hull_plane_facesV2 import face_area, make_clipping_face
from jicang.platform_compartment_linesV2 import edge_length


class DeckRangeTest(unittest.TestCase):
    tol = 0.002
    stations = (("FR0", 0), ("FR10", 200), ("FR20", 700), ("FR30", 1000), ("FR40", 1200))

    def setUp(self):
        # Parallel sides give a 1000 x 1000 plate and an 800 mm wide template.
        hull = compound(make_clipping_face("y", (0, y, 0), {"x": (-50, 1050), "z": (-100, 100)})
                        for y in (-500, 500))
        self.deck = DeckCase("TEST", 0, (0, 1000), (-600, 600), (500, 0), (), None)
        self.original = build_base_deck(hull, self.deck, self.tol)
        self.trimmer = DeckBoundaryTrimmer(hull, self.tol)

    def trim(self, pair=None, zs=(0,), clearance=50):
        settings = DeckBoundarySettings(zs, (-400, 0, 400), clearance, 80, {"TEST": pair} if pair else {})
        self.export = []
        return self.trimmer.trim(self.deck, self.original, self.stations, settings, fr_shapes=self.export)

    def test_start_terminates_plate_and_end_restores_hull(self):
        full, baseline = self.trim()
        self.assertAlmostEqual(full.area, 800000)
        self.assertFalse(self.export)
        plate, report = self.trim(("FR10", "FR20"))
        self.assertEqual(report["selected_points_mm"], baseline["selected_points_mm"])
        self.assertEqual(report["trimmed_x_mm"], [200, 1000])
        # 500 x 800 inside the window, plus 300 x 1000 after the end FR.
        self.assertAlmostEqual(plate.area, 700000)
        self.assertAlmostEqual(report["removed_area_mm2"], 300000)
        self.assertFalse(_point_on_panel(plate.face, gp_Pnt(100, 0, 0), self.tol))
        self.assertTrue(_point_on_panel(plate.face, gp_Pnt(200, 0, 0), self.tol))
        for y in (-450, 450):
            for x, kept in ((100, False), (400, False), (800, True)):
                self.assertEqual(_point_on_panel(plate.face, gp_Pnt(x, y, 0), self.tol), kept)
        exported, = [part for part in self.export if part.ShapeType() == TopAbs_FACE]
        self.assertAlmostEqual(face_area(exported), 400000)
        self.assertEqual(report["fr_boundary"]["edge_count"], 2)

    def test_opening_across_end_station_is_one_hole(self):
        plate, _ = self.trim(("FR10", "FR20"))
        hole = make_clipping_face("z", (700, 0, 0), {"x": (650, 750), "y": (-50, 50)})
        cutter = (0, 0, hole, breptools.OuterWire(hole))
        (face, openings), = cut_deck_panels(((self.deck, plate.face),), (cutter,), self.tol)
        self.assertEqual(len(openings), 1)
        self.assertEqual(len(inner_wires(face)), 1)
        self.assertAlmostEqual(face_area(face), 690000)

    def test_partial_coverage_and_empty_intersection(self):
        plate, report = self.trim(("FR20", "FR40"))
        self.assertEqual(report["fr_boundary"]["active_x_mm"], [700, 1000])
        self.assertAlmostEqual(plate.area, 240000)
        for pair, zs in ((("FR30", "FR40"), (0,)), (("FR10", "FR20"), ())):
            plate, report = self.trim(pair, zs)
            self.assertIs(plate, self.original)
            self.assertEqual(report["removed_area_mm2"], 0)
            self.assertFalse(self.export)

    def test_unusable_template_still_respects_start(self):
        plate, report = self.trim(("FR10", "FR20"), clearance=600)
        self.assertEqual(report["fr_boundary"]["template_skip_reason"], "no_valid_center_station")
        self.assertEqual(report["trimmed_x_mm"], [200, 1000])
        self.assertAlmostEqual(plate.area, 800000)
        self.assertFalse(self.export)

    def test_overlay_curve_stops_at_merged_vertex(self):
        edge = BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(100.005, 0, 0)).Edge()
        BRep_Builder().UpdateVertex(topexp.LastVertex(edge), gp_Pnt(100, 0, 0), 0.01)
        self.assertAlmostEqual(edge_length(trim_overlay_overrun(edge, self.tol)), 100)
        self.assertAlmostEqual(edge_length(edge), 100.005)
