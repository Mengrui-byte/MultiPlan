"""方案参数 → Y/Z/X 候选位置（小数据：H2873 方案里用到的字段 + 两个舱段）。"""
import unittest
from pathlib import Path

from multiplan.cargo.layout.candidates import x_candidates, y_candidates, z_candidates

FIXTURES = Path(__file__).resolve().parents[3] / "fixtures" / "cargo"
SCHEME = FIXTURES / "scheme_h2873_min.json"
X_LIST = FIXTURES / "x_list_two_holds.json"


class YCandidatesTest(unittest.TestCase):
    def setUp(self):
        self.panels, self.stiffeners = y_candidates(SCHEME)

    def test_panels_are_scheme_y_list(self):
        self.assertEqual(self.panels[0], 0.0)
        self.assertAlmostEqual(self.panels[-1], 25550.0, places=3)

    def test_each_interval_split_into_equal_parts_without_endpoints(self):
        # 1.2 均分数量 = 3：每个 y_list 区间内部有 2 根纵骨
        self.assertEqual(self.stiffeners[:4], [910.0, 1820.0, 3570.0, 4410.0])
        self.assertFalse(set(self.stiffeners) & set(self.panels))

    def test_double_skin_split_with_its_own_count(self):
        # 内壳 25550 到船壳 28000（0.16_半船宽），3.3 均分数量 = 3
        self.assertEqual(self.stiffeners[-2:], [26366.666667, 27183.333333])
        self.assertEqual(len(self.stiffeners), 22)
        self.assertEqual(self.stiffeners, sorted(self.stiffeners))


class ZCandidatesTest(unittest.TestCase):
    def setUp(self):
        self.panels, self.stiffeners = z_candidates(SCHEME)

    def test_panels_add_base_line_and_main_deck(self):
        self.assertEqual(self.panels[0], 0)
        self.assertEqual(self.panels[1], 2300.0)
        self.assertEqual(self.panels[-1], 30200)

    def test_double_bottom_uses_watertight_spacing(self):
        self.assertEqual(self.stiffeners[:2], [793, 1586])

    def test_torsion_box_spacing_up_to_hatch_coaming_deck(self):
        # 舱口围甲板 32150 - 抗扭箱高 3715 = 28435，往上每 668 一根
        self.assertEqual(self.stiffeners[-5:], [29103, 29771, 30439, 31107, 31775])
        self.assertLess(self.stiffeners[-1], 32150)
        self.assertEqual(len(self.stiffeners), 23)


class XCandidatesTest(unittest.TestCase):
    def test_bottom_and_top_frames_per_hold(self):
        bottom, top = x_candidates(SCHEME, X_LIST)
        self.assertEqual(bottom, [280000.0, 283150.0, 286300.0, 289450.0, 292600.0,
                                  292600.0, 295750.0, 298900.0, 302050.0, 305200.0])
        # 顶部不含首个舱壁
        self.assertEqual(top, [284200.0, 288400.0, 292600.0, 292600.0, 296800.0, 301000.0, 305200.0])


if __name__ == "__main__":
    unittest.main()
