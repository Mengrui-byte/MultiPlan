"""Full-length synthetic shell checks for the packaged FR settings."""
from pathlib import Path
import unittest

from OCC.Core.gp import gp_Pnt
from engine_room.camber import build_camber
from engine_room.deck_boundary import DeckBoundaryTrimmer, _point_on_panel
from engine_room.geometry import compound
from engine_room.model import load_case
from engine_room.overview import deck_pieces, build_piece, _bounds
from jicang.hull_plane_facesV2 import make_clipping_face

CASE = load_case(Path(__file__).parent / "cases" / "engine_room_all_layers.json")
TOL = CASE.tolerance_mm


class FullLengthDecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.hull = compound(make_clipping_face("y", (0, y, 0),
                           {"x": (-5000, 90000), "z": (-5000, 36000)})
                            for y in (-25500., 25500.))
        cls.settings = CASE.deck_boundary_trim
        cls.by_id = {d.panel_id: d for d in CASE.decks}
        cls.x = dict(CASE.profile_stations)

    def test_only_two_template_layers(self):
        active = {i for i, deck in self.by_id.items() if self.settings.applies_to(deck, TOL)}
        self.assertEqual(active, {"DECK_3RD", "DECK_4TH"})
        self.assertEqual(set(self.settings.fr_ranges), active)

    def test_start_and_transition_on_extended_shell(self):
        for name, start, end in (("DECK_3RD", "FR24", "FR64"), ("DECK_4TH", "FR46", "FR85")):
            with self.subTest(deck=name):
                pieces, ranges = deck_pieces([self.by_id[name]], self.hull, CASE.overview, TOL,
                                             stations=CASE.profile_stations)
                deck, = pieces
                self.assertAlmostEqual(ranges[0]["coverage_x_mm"][0], self.x["FR12"], delta=TOL)
                raw = build_piece(self.hull, deck, TOL)
                trimmed, report = DeckBoundaryTrimmer(self.hull, TOL).trim(
                    deck, raw, CASE.profile_stations, self.settings)
                self.assertEqual(report["status"], "applied")
                self.assertEqual(report["fr_boundary"]["stations"], (start, end))
                self.assertNotIn("template_skip_reason", report["fr_boundary"])
                self.assertAlmostEqual(_bounds(trimmed.face)[0], self.x[start], delta=TOL)
                self.assertAlmostEqual(_bounds(trimmed.face)[3], self.x["FR95"], delta=TOL)
                def inside(x, y):
                    return _point_on_panel(trimmed.face, gp_Pnt(x, y, deck.z_mm), TOL)
                self.assertFalse(inside(self.x[start] - 50., 0.))
                self.assertTrue(inside(self.x[start] + 50., 0.))
                for y in (-24700., 24700.):
                    self.assertFalse(inside(self.x[end] - 50., y))
                    self.assertTrue(inside(self.x[end] + 50., y))

    def test_uncut_camber_both_sides(self):
        deck = self.by_id[CASE.overview.upper_panel_id]
        raw = build_piece(self.hull, deck, TOL)
        parts = list(build_camber(self.hull, deck, raw, None, CASE.overview.upper_profile_yz_mm, TOL))
        self.assertEqual(len(parts), 3)
        for i, expected in enumerate([(-25500, -19300), (-19300, 19300), (19300, 25500)]):
            bounds = _bounds(parts[i][1].face)
            self.assertAlmostEqual(bounds[1], expected[0], delta=TOL)
            self.assertAlmostEqual(bounds[4], expected[1], delta=TOL)
            self.assertAlmostEqual(bounds[2], 30150. if i == 1 else 30000., delta=TOL)
            self.assertAlmostEqual(bounds[5], 30150., delta=TOL)


if __name__ == "__main__":
    unittest.main()
