"""Regression checks for the FR22 start and the sloped upper deck."""
from pathlib import Path
import unittest

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCC.Core.gp import gp_Pnt
from engine_room.compartment_faces import deduplicate_compartment_faces
from engine_room.geometry import compound
from engine_room.model import load_case
from engine_room.overview import deck_pieces, build_piece, _bounds

CASE = load_case(Path(__file__).parent / "cases/engine_room_all_layers.json")
BOTTOM = next(d for d in CASE.decks if d.panel_id == CASE.overview.bottom_panel_id)


def shell_section(start, end=78480):
    return BRepPrimAPI_MakeBox(
        gp_Pnt(start, -18000, -120), gp_Pnt(end, 18000, 4700)
    ).Shape()


class BottomExtent(unittest.TestCase):
    def check_extent(self, hull, expected):
        parts, ranges = deck_pieces([BOTTOM], hull, CASE.overview, CASE.tolerance_mm,
                                    stations=CASE.profile_stations)
        self.assertEqual(ranges[0]["target_x_mm"], [17796., 78480.])
        self.assertEqual(ranges[0]["coverage_x_mm"], [expected, 78480.])
        self.assertEqual(ranges[0]["not_generated_x_mm"],
                         [[17796., expected]] if expected > 17796 else [])
        first = build_piece(hull, parts[0], CASE.tolerance_mm)
        self.assertAlmostEqual(_bounds(first.face)[0], expected, delta=CASE.tolerance_mm)
        self.assertEqual(parts[0].x_bounds_mm[1], 39740.)
        self.assertEqual(len(parts), 5)

    def test_full_hull_stops_at_fr22(self):
        self.check_extent(shell_section(0), 17796.)

    def test_hull_starts_at_fr22(self):
        self.check_extent(shell_section(17796), 17796.)

    def test_shorter_hull(self):
        self.check_extent(shell_section(24530), 24530.)

    def test_local_fr46_limit(self):
        self.check_extent(shell_section(37130), 37130.)

    def test_no_jump_across_gap(self):
        hull = compound((shell_section(0, 24530), shell_section(27574)))
        self.check_extent(hull, 27574.)


def sample_strip(x0, x1, slope=True):
    wire = BRepBuilderAPI_MakePolygon()
    for x, y in ((x0, 19300), (x1, 19300), (x1, 23000), (x0, 23000)):
        z = 30150 - (y - 19300) * 150 / 6200 if slope else 30150
        wire.Add(gp_Pnt(x, y, z))
    wire.Close()
    return BRepBuilderAPI_MakeFace(wire.Wire()).Face()


class InclinedDeduplication(unittest.TestCase):
    def check_fraction(self, room_face, fraction):
        kept, summary = deduplicate_compartment_faces(
            (("ROOM", (room_face,)),), (("UPPER_DECK-C03", sample_strip(0, 1000)),),
            CASE.tolerance_mm)
        self.assertEqual(len(kept["ROOM"]), int(fraction > 0))
        self.assertAlmostEqual(summary["retained_area_mm2"] / summary["source_area_mm2"],
                               fraction, places=7)

    def test_full_overlap(self):
        self.check_fraction(sample_strip(0, 1000), 0.)

    def test_partial_overlap(self):
        self.check_fraction(sample_strip(500, 1500), .5)

    def test_common_edge_only(self):
        self.check_fraction(sample_strip(0, 1000, slope=False), 1.)


if __name__ == "__main__":
    unittest.main()
