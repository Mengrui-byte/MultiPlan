import unittest

from multiplan.cargo.layout.section_list import remove_duplicate_sections


class RemoveDuplicateSectionsTest(unittest.TestCase):
    def test_keeps_first_occurrence_order(self):
        a, b = {"z": 1, "y1": 2}, {"z": 3, "y1": None}
        self.assertEqual(remove_duplicate_sections([a, b, {"y1": 2, "z": 1}, b]), [a, b])


if __name__ == "__main__":
    unittest.main()
