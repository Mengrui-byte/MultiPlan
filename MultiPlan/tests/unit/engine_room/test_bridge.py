"""货舱方案 → 机舱 case 联动测试（不跑 OCC 几何）。"""
import json
import tempfile
import unittest
from pathlib import Path

import multiplan.engine_room.bridge as ers


def template():
    package = ers.find_package_dir({})
    path = ers.template_case_path({}, package)
    return json.loads(path.read_text(encoding="utf-8-sig"))


def scheme(y_list, count=3):
    return {"y_list": y_list, "1.2_纵骨间距1_均分数量": count}


H2860_Y = [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 23100]


class BuildCaseTest(unittest.TestCase):
    def test_h2860_scheme_reproduces_template(self):
        base = template()
        case, _ = ers.build_case(scheme(H2860_Y), base)
        self.assertEqual(case["layout_rules"]["longitudinal_beam_offsets_mm"],
                         base["layout_rules"]["longitudinal_beam_offsets_mm"])
        self.assertEqual(case["layout_rules"]["deck_longitudinals"]["positions_mm"],
                         base["layout_rules"]["deck_longitudinals"]["positions_mm"])
        self.assertEqual(case["overview"]["longitudinal_bulkheads"], base["overview"]["longitudinal_bulkheads"])
        self.assertEqual(case["overview"]["wall_bay_ids"], base["overview"]["wall_bay_ids"])
        self.assertEqual(case["compartment_stiffening"], base["compartment_stiffening"])

    def test_extra_girder_moves_inner_hull_wall(self):
        y = [0, 2730, 5250, 7770, 10290, 12810, 15330, 17850, 20370, 22890, 25550]
        case, _ = ers.build_case(scheme(y), template())
        walls = {w["id"]: w["y_mm"] for w in case["overview"]["longitudinal_bulkheads"]}
        self.assertEqual(walls["LONG-BULKHEAD-Y+25550"], 25550)
        self.assertEqual(walls["LONG-BULKHEAD-Y-25550"], -25550)
        self.assertEqual(walls["LONG-BULKHEAD-Y+7770"], 7770)
        self.assertEqual(set(case["overview"]["wall_bay_ids"]), set(walls))
        self.assertEqual(case["layout_rules"]["deck_longitudinals"]["confirmed_max_abs_y_mm"], 25550)
        self.assertEqual(case["layout_rules"]["longitudinal_beam_offsets_mm"], y)

    def test_division_count_drives_longitudinals(self):
        y = [0, 3000, 6000, 9000, 12000]
        case, _ = ers.build_case(scheme(y, count=4), template())
        expected = [750, 1500, 2250, 3750, 4500, 5250, 6750, 7500, 8250, 9750, 10500, 11250]
        self.assertEqual(case["layout_rules"]["deck_longitudinals"]["positions_mm"], expected)
        rules = {r["id"]: r["values_mm"] for r in case["compartment_stiffening"]["rules"]}
        self.assertEqual(rules["Y_MAIN_X"], [0, 3000, 6000, 9000, 12000, -3000, -6000, -9000, -12000])
        self.assertEqual(rules["Y_ORDINARY_Z"], sorted([-v for v in expected] + expected))

    def test_too_few_girders_for_inner_wall_raises(self):
        with self.assertRaises(ers.EngineRoomError):
            ers.build_case(scheme([0, 2730, 5250, 7770]), template())

    def test_bad_scheme_values_raise(self):
        for bad in (scheme(None), scheme([0, "x"]), scheme([0]), scheme([0, 100], count=0)):
            with self.assertRaises(ers.EngineRoomError):
                ers.build_case(bad, template())

    def test_enabled_flag(self):
        self.assertTrue(ers.is_enabled({}))
        self.assertTrue(ers.is_enabled({ers.SCHEME_KEY_ENABLED: "是"}))
        self.assertFalse(ers.is_enabled({ers.SCHEME_KEY_ENABLED: "否"}))


class PrepareCaseTest(unittest.TestCase):
    def test_case_file_validates_with_absolute_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            prepared = ers.prepare_case(scheme(H2860_Y), None, Path(tmp))
            case = json.loads(prepared["case_path"].read_text(encoding="utf-8"))
            for key in ("hull_igs", "opening_igs", "compartment_dir"):
                self.assertTrue(Path(case[key]).is_absolute(), key)
                self.assertTrue(Path(case[key]).exists(), key)

    def test_bad_package_dir_raises(self):
        with self.assertRaises(ers.EngineRoomError):
            ers.find_package_dir({ers.SCHEME_KEY_PACKAGE: "no/such/dir"})


if __name__ == "__main__":
    unittest.main()
