"""dk2_sections 按 yz_x 区间过滤。"""
import json
import tempfile
import unittest
from pathlib import Path

from multiplan.cargo.layout.section_filter import filter_sections, filter_yz_x_file, yz_x_is_within

RECORDS = [
    {"z": 1, "yz_x": [100, 200]},
    {"z": 2, "yz_x": [250, 150]},      # 端点反序
    {"z": 3, "yz_x": [50, 200]},       # 越界
    {"z": 4, "yz_x": [100]},           # 不是两个端点
    {"z": 5, "yz_x": [True, 200]},     # bool 不算坐标
    {"z": 6},
    "not a record",
]


class SectionFilterTest(unittest.TestCase):
    def test_interval_must_be_fully_inside(self):
        self.assertTrue(yz_x_is_within([100, 200], 100, 200))
        self.assertTrue(yz_x_is_within([200, 100], 0, 300))
        self.assertFalse(yz_x_is_within([99, 200], 100, 200))
        self.assertFalse(yz_x_is_within("12", 0, 100))

    def test_invalid_bounds_rejected(self):
        with self.assertRaises(ValueError):
            yz_x_is_within([1, 2], 10, 0)
        with self.assertRaises(ValueError):
            filter_sections({}, 0, 1)

    def test_filter_keeps_only_valid_records_inside(self):
        kept = filter_sections(RECORDS, 100, 300)
        self.assertEqual([r["z"] for r in kept], [1, 2])

    def test_filter_file_in_place(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "dk2_sections.json"
            path.write_text(json.dumps(RECORDS), encoding="utf-8")
            filter_yz_x_file(path, 100, 300)
            self.assertEqual([r["z"] for r in json.loads(path.read_text(encoding="utf-8"))], [1, 2])


if __name__ == "__main__":
    unittest.main()
