"""半船宽解析：方案显式值优先，单位 m/mm 自动识别。"""
import os
import tempfile
import unittest

from multiplan.cargo.layout import hull_breadth


class HullBreadthTest(unittest.TestCase):
    def test_breadth_unit_detection(self):
        self.assertEqual(hull_breadth._breadth_to_half_mm(51), 25500.0)
        self.assertEqual(hull_breadth._breadth_to_half_mm(51000), 25500.0)
        self.assertIsNone(hull_breadth._breadth_to_half_mm(0))
        self.assertIsNone(hull_breadth._breadth_to_half_mm("abc"))
        self.assertIsNone(hull_breadth._breadth_to_half_mm(float("nan")))

    def test_explicit_scheme_value_wins(self):
        self.assertEqual(hull_breadth.resolve_hull_half_breadth({"0.16_半船宽": 28000}), 28000)
        self.assertEqual(hull_breadth.resolve_hull_half_breadth({"半船宽": 28}), 28000.0)

    def test_nothing_found_returns_none(self):
        # 还会回退到 cwd/data/stepinfo/steps_result.json，所以 cwd 也切到空目录
        old_cwd = os.getcwd()
        with tempfile.TemporaryDirectory() as tmp:
            os.chdir(tmp)
            try:
                self.assertIsNone(hull_breadth.resolve_hull_half_breadth({}, project_root=tmp))
            finally:
                os.chdir(old_cwd)


if __name__ == "__main__":
    unittest.main()
