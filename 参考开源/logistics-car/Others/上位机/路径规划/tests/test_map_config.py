import unittest


class MapConfigTests(unittest.TestCase):
    def test_map_metadata_contains_chinese_labels(self):
        from path_planner.map_config import make_default_map

        plan_map = make_default_map()
        self.assertEqual(plan_map.labels["启停区1"], "启停区1")
        self.assertEqual(plan_map.labels["粗加工区"], "粗加工区")


if __name__ == "__main__":
    unittest.main()
