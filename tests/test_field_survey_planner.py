import importlib.util
import inspect
import os
import sys
import unittest
from pathlib import Path

from shapely.geometry import LineString

from geozigzag.field_survey.estimator import estimate_field
from geozigzag.field_survey.models import PlannerSettings
from geozigzag.field_survey.payload import build_planner_payload
from geozigzag.field_survey.synthetic import make_parallel_wall_case
from geozigzag.field_survey.validation import evaluate_estimate
from geozigzag.geometry import ll_to_xy


def load_coverage_request():
    source = os.environ.get("GEZIGZAG_PLANNER_SOURCE")
    if source:
        path = Path(source).resolve()
        module_name = "geozigzag._field_survey_planner_under_test"
        spec = importlib.util.spec_from_file_location(module_name, path)
        if spec is None or spec.loader is None:
            raise RuntimeError(f"Cannot load planner source at {path}.")
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
    else:
        from geozigzag import robot_coverage as module
    if "row_anchor" not in inspect.signature(module.generate_robot_coverage).parameters:
        raise unittest.SkipTest("The local planner has not integrated measured-lane inputs yet.")
    return module.coverage_request


class FieldSurveyPlannerIntegrationTests(unittest.TestCase):
    def test_payload_plans_two_interior_lanes_clear_of_observed_wall_buffers(self):
        coverage_request = load_coverage_request()
        for bearing in (0.0, 35.0, 90.0):
            with self.subTest(bearing=bearing):
                case = make_parallel_wall_case(
                    seed=47,
                    row_direction_deg=bearing,
                    noise_std_m=0.005,
                    missing_observation_probability=0.0,
                    outlier_probability=0.0,
                    endpoint_evidence=True,
                )
                estimate = estimate_field(case.dataset)
                settings = PlannerSettings()
                payload = build_planner_payload(estimate, settings)
                result = coverage_request(payload)

                self.assertEqual(result["rows"], 2)
                self.assertEqual(len(result["row_paths"]), 2)
                metrics = evaluate_estimate(estimate, case.truth, result)
                self.assertLess(metrics.mean_lateral_route_error_m, 0.1)
                self.assertLess(metrics.max_lateral_route_error_m, 0.1)
                self.assertTrue(metrics.lane_count_correct)
                self.assertTrue(metrics.collision_free)
                origin = result["origin_wgs84"]
                route = LineString(
                    [
                        ll_to_xy(point["latitude"], point["longitude"], *origin)
                        for point in result["waypoints"]
                    ]
                )
                for wall in payload["crop_walls"]:
                    wall_line = LineString([ll_to_xy(*point, *origin) for point in wall])
                    self.assertFalse(
                        route.intersects(wall_line.buffer(settings.robot.clearance_m))
                    )


if __name__ == "__main__":
    unittest.main()
