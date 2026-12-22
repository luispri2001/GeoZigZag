import csv
from pathlib import Path
import tempfile
import unittest

from experiments.phase3a.execution.contacts import analyze_contacts


HEADER = ["stamp_ns", "collision1", "collision2", "x", "y", "z", "points"]


def collision_rows(path: Path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        writer.writerows(rows)


class ContactEpisodeTests(unittest.TestCase):
    def test_sustained_contact_and_two_robot_links_count_one_plant_episode(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [
                [100, "wildboar_sim::left_wheel::collision", "plant_r002_p0003::plant::stem", 1, 2, .4, 2],
                [110, "wildboar_sim::body::collision", "plant_r002_p0003::plant::stem", 1, 2, .4, 1],
                [120, "wildboar_sim::right_wheel::collision", "plant_r002_p0003::plant::stem", 1, 2, .4, 3],
            ])
            report = analyze_contacts(path, gap_ns=50)
        self.assertEqual(report["raw_contact_rows"], 3)
        self.assertEqual(report["raw_contact_points"], 6)
        self.assertEqual(report["distinct_plants_affected"], 1)
        self.assertEqual(len(report["plant_episodes"]), 1)
        self.assertEqual(report["plant_episodes"][0]["duration_s"], 20e-9)
        self.assertEqual(len(report["crop_pair_episodes"]), 3)
        self.assertEqual(report["plant_episodes"][0]["parts"], ["stem"])
        self.assertTrue(report["plant_episodes"][0]["right_censored"])

    def test_ground_wheel_contact_is_filtered_body_ground_is_retained(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [
                [1, "wildboar_sim::left_wheel::collision", "field::link::collision", 0, 0, 0, 4],
                [2, "wildboar_sim::base_link::collision", "field::link::collision", 0, 0, .1, 1],
            ])
            report = analyze_contacts(path, end_stamp_ns=100_000_000)
        self.assertEqual(report["ground_wheel_rows_filtered"], 1)
        self.assertEqual(report["ground_wheel_points_filtered"], 4)
        self.assertEqual(len(report["other_collision_episodes"]), 1)
        self.assertEqual(report["other_models_affected"], ["field"])
        self.assertFalse(report["other_collision_episodes"][0]["right_censored"])

    def test_separated_contact_rows_form_two_episodes_and_two_unique_plants(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [
                [10, "wildboar_sim::bumper::collision", "plant_r000_p0001::plant::stem", 0, 0, 1, 1],
                [100, "wildboar_sim::bumper::collision", "plant_r000_p0001::plant::stem", 0, 0, 1, 1],
                [110, "wildboar_sim::bumper::collision", "plant_r000_p0002::plant::canopy_mesh", 0, 1, 1, 1],
            ])
            report = analyze_contacts(path, gap_ns=50, end_stamp_ns=200)
        self.assertEqual(report["distinct_plants_affected"], 2)
        self.assertEqual(len(report["crop_pair_episodes"]), 3)
        self.assertEqual(len(report["plant_episodes"]), 3)
        self.assertTrue(all(not episode["right_censored"] for episode in report["plant_episodes"]))
        self.assertEqual(report["plant_episodes"][-1]["parts"], ["foliage"])

    def test_explicit_plant_manifest_maps_scoped_model_to_stable_id(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [[1, "wildboar_sim::bumper", "crop_17::stem", 0, 0, 0, 1]])
            report = analyze_contacts(path, plant_ids={"crop_17": "plotA-row2-plant5"})
            unknown = analyze_contacts(path, plant_ids={"crop_18": "other"})
            namespaced_unknown = analyze_contacts(
                path, plant_ids={"plant_r002_p0003": "declared-only"}
            )
        self.assertEqual(report["plant_episodes"][0]["plant_id"], "plotA-row2-plant5")
        self.assertEqual(unknown["distinct_plants_affected"], 0)
        self.assertEqual(namespaced_unknown["distinct_plants_affected"], 0)
        self.assertEqual(len(unknown["other_collision_episodes"]), 1)

    def test_out_of_order_rows_are_sorted_and_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [
                [20, "wildboar_sim::bumper", "plant_r001_p0001::stem", 0, 0, 0, 1],
                [10, "wildboar_sim::bumper", "plant_r001_p0001::stem", 0, 0, 0, 1],
            ])
            report = analyze_contacts(path, gap_ns=20)
        self.assertEqual(report["rows_reordered_for_analysis"], 1)
        self.assertEqual(len(report["plant_episodes"]), 1)
        self.assertEqual(report["plant_episodes"][0]["first_stamp_ns"], 10)

    def test_malformed_contact_rows_fail_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [[1, "wildboar_sim::bumper", "plant_r001_p0001::stem", "nan", 0, 0, 1]])
            with self.assertRaisesRegex(ValueError, "invalid contact row"):
                analyze_contacts(path)

    def test_missing_header_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            path.write_text("stamp_ns,collision1\n1,a\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "must include"):
                analyze_contacts(path)

    def test_end_stamp_before_contact_fails_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "contacts.csv"
            collision_rows(path, [[20, "wildboar_sim::bumper", "plant_r001_p0001::stem", 0, 0, 0, 1]])
            with self.assertRaisesRegex(ValueError, "cannot precede"):
                analyze_contacts(path, end_stamp_ns=19)

    def test_truncated_trailing_line_requires_opt_in_and_never_drops_interior_rows(self):
        with tempfile.TemporaryDirectory() as directory:
            clean = Path(directory) / "clean.csv"
            collision_rows(clean, [
                [10, "wildboar_sim::left_wheel::collision", "field::link::collision", 0, 0, 0, 4],
                [20, "wildboar_sim::bumper::collision", "plant_r001_p0001::plant::stem", 1.0, -1.05, 0.4, 2],
            ])
            clean_report = analyze_contacts(clean, allow_truncated_tail=True)
            self.assertEqual(clean_report["truncated_tail_rows"], 0)

            truncated = Path(directory) / "truncated.csv"
            truncated.write_text(
                clean.read_text(encoding="utf-8") + "16233000000",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "invalid contact row 4"):
                analyze_contacts(truncated)

            report = analyze_contacts(truncated, allow_truncated_tail=True)
            self.assertEqual(report["truncated_tail_rows"], 1)
            self.assertEqual(report["raw_contact_rows"], 2)
            self.assertEqual(report["ground_wheel_rows_filtered"], 1)
            self.assertEqual(report["crop_contact_rows"], 1)
            self.assertEqual(report["distinct_plants_affected"], 1)

            interior_bad = Path(directory) / "interior_bad.csv"
            interior_bad.write_text(
                "stamp_ns,collision1,collision2,x,y,z,points\n"
                "10,wildboar_sim::bumper\n"
                "20,wildboar_sim::bumper,plant_r001_p0001::stem,0,0,0,1\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "invalid contact row 2"):
                analyze_contacts(interior_bad, allow_truncated_tail=True)


if __name__ == "__main__":
    unittest.main()
