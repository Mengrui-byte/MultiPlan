"""参数表格里文本 ↔ 数值的转换。"""
import unittest

from multiplan.ui.value_utils import parse_scalar, parse_value_list, value_to_text


class ValueUtilsTest(unittest.TestCase):
    def test_parse_scalar(self):
        self.assertEqual(parse_scalar(" 12 "), 12)
        self.assertEqual(parse_scalar("-1.5"), -1.5)
        self.assertEqual(parse_scalar(".5"), 0.5)
        self.assertEqual(parse_scalar("是"), "是")
        self.assertEqual(parse_scalar(""), "")
        self.assertEqual(parse_scalar(3), 3)

    def test_parse_value_list_separators(self):
        self.assertEqual(parse_value_list("793，793、793；1.5"), [793, 793, 793, 1.5])
        self.assertEqual(parse_value_list("1 2\t3\n4"), [1, 2, 3, 4])
        self.assertEqual(parse_value_list("[965, 965]"), [965, 965])
        self.assertIsNone(parse_value_list("   "))

    def test_value_to_text_round_trip(self):
        self.assertEqual(value_to_text([793, 1.5]), "793, 1.5")
        self.assertEqual(value_to_text(None), "")
        self.assertEqual(parse_value_list(value_to_text([3150, 3150])), [3150, 3150])


if __name__ == "__main__":
    unittest.main()
