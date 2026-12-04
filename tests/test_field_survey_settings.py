import unittest

from geozigzag.field_survey.models import PlannerSettings


class PlannerSettingsTests(unittest.TestCase):
    def test_turn_clearance_margin_cannot_be_negative(self):
        with self.assertRaisesRegex(ValueError, "[Tt]urn clearance margin"):
            PlannerSettings(turn_clearance_margin_m=-0.1)


if __name__ == "__main__":
    unittest.main()
