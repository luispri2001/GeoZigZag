import inspect
import json
import sys
import tempfile
import threading
import time
import unittest
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen


from geozigzag import web_server as osm


class OsmSemanticPreloadTests(unittest.TestCase):
    def setUp(self) -> None:
        self.bbox = osm.BBox(41.999, -5.001, 42.002, -4.998)

    def test_query_requests_supported_public_layers(self) -> None:
        query = osm.overpass_query(self.bbox)
        for expression in (
            '["building"]',
            '["natural"="water"]',
            '["landuse"="reservoir"]',
            '["natural"="wood"]',
            '["landuse"="forest"]',
            '["natural"="scrub"]',
            '["natural"="shrubbery"]',
            '["natural"="heath"]',
            '["landcover"="shrubs"]',
        ):
            self.assertIn(expression, query)
        self.assertIn("out geom;", query)

    def test_way_polygons_are_classified_and_get_centers(self) -> None:
        elements = []
        tag_sets = (
            {"building": "yes"},
            {"natural": "water"},
            {"landuse": "forest"},
            {"natural": "scrub"},
        )
        for index, tags in enumerate(tag_sets, start=1):
            west = -5.0 + index * 0.0002
            elements.append(
                {
                    "type": "way",
                    "id": index,
                    "tags": tags,
                    "geometry": [
                        {"lat": 42.0, "lon": west},
                        {"lat": 42.0, "lon": west + 0.0001},
                        {"lat": 42.0001, "lon": west + 0.0001},
                        {"lat": 42.0001, "lon": west},
                        {"lat": 42.0, "lon": west},
                    ],
                }
            )

        features = osm.parse_semantic_features({"elements": elements}, self.bbox)

        self.assertEqual(
            {feature["kind"] for feature in features},
            {"building", "water", "forest", "scrub"},
        )
        for feature in features:
            self.assertGreater(feature["areaM2"], 50.0)
            self.assertEqual(len(feature["center"]), 2)
            self.assertEqual(feature["source"], "OpenStreetMap")

    def test_equivalent_shrub_tags_are_normalized_to_scrub(self) -> None:
        for tags in (
            {"natural": "scrub"},
            {"natural": "shrubbery"},
            {"natural": "heath"},
            {"landcover": "shrubs"},
        ):
            self.assertEqual(osm.semantic_kind(tags), "scrub")

    def test_relation_outer_fragments_are_joined(self) -> None:
        relation = {
            "type": "relation",
            "id": 99,
            "tags": {"natural": "wood", "name": "Example wood"},
            "members": [
                {
                    "role": "outer",
                    "geometry": [
                        {"lat": 42.0, "lon": -5.0},
                        {"lat": 42.0, "lon": -4.9998},
                        {"lat": 42.0002, "lon": -4.9998},
                    ],
                },
                {
                    "role": "outer",
                    "geometry": [
                        {"lat": 42.0002, "lon": -4.9998},
                        {"lat": 42.0002, "lon": -5.0},
                        {"lat": 42.0, "lon": -5.0},
                    ],
                },
            ],
        }

        features = osm.parse_semantic_features({"elements": [relation]}, self.bbox)

        self.assertEqual(len(features), 1)
        self.assertEqual(features[0]["kind"], "forest")
        self.assertEqual(features[0]["name"], "Example wood")
        self.assertGreater(features[0]["areaM2"], 100.0)

    def test_complete_tile_cache_is_reused_and_clipped(self) -> None:
        bbox = osm.BBox(42.0001, -4.9999, 42.0002, -4.9998)
        tile_key, tile_bbox = osm.tiles_for_bbox(bbox)[0]
        ring = [
            [tile_bbox.south, tile_bbox.west],
            [tile_bbox.south, tile_bbox.east],
            [tile_bbox.north, tile_bbox.east],
            [tile_bbox.north, tile_bbox.west],
            [tile_bbox.south, tile_bbox.west],
        ]
        feature = {
            "id": "relation/1/forest",
            "kind": "forest",
            "ring": ring,
            "bbox": osm.route_bbox(ring),
            "center": [42.0, -5.0],
            "areaM2": 1.0,
        }
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            payload = {"features": [feature]}
            (output / osm.tile_filename(tile_key)).write_text(
                json.dumps(payload),
                encoding="utf-8",
            )
            cached = osm.read_cached_bbox(output, bbox)

        self.assertIsNotNone(cached)
        self.assertEqual(len(cached), 1)
        self.assertEqual(cached[0]["kind"], "forest")
        self.assertTrue(bbox.south <= cached[0]["center"][0] <= bbox.north)
        self.assertTrue(bbox.west <= cached[0]["center"][1] <= bbox.east)

    def test_downloaded_bbox_is_written_as_complete_reusable_tiles(self) -> None:
        request = osm.BBox(42.0001, -4.9999, 42.0002, -4.9998)
        coverage = osm.tile_cover_bbox(request)
        ring = [
            [coverage.south, coverage.west],
            [coverage.south, coverage.east],
            [coverage.north, coverage.east],
            [coverage.north, coverage.west],
            [coverage.south, coverage.west],
        ]
        feature = {
            "id": "way/7/building",
            "kind": "building",
            "ring": ring,
            "bbox": osm.route_bbox(ring),
            "center": [42.0, -5.0],
            "areaM2": 1.0,
        }
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            osm.write_semantic_bbox_cache(output, coverage, [feature])
            cached = osm.read_cached_bbox(output, request)

        self.assertIsNotNone(cached)
        self.assertEqual(len(cached), 1)
        self.assertEqual(cached[0]["kind"], "building")

    def test_dem_grid_samples_cell_centres(self) -> None:
        class Elevation:
            def elevation_m(self, latitude, longitude):
                return latitude * 10.0 + longitude

        bbox = osm.BBox(42.0, -5.0, 42.2, -4.8)
        grid = osm.sample_dem_grid(Elevation(), bbox, rows=2, cols=2)

        self.assertEqual(len(grid), 2)
        self.assertEqual(len(grid[0]), 2)
        self.assertAlmostEqual(grid[0][0], 42.05 * 10.0 - 4.95)
        self.assertAlmostEqual(grid[1][1], 42.15 * 10.0 - 4.85)

    def test_dem_grid_rejects_unbounded_cell_count(self) -> None:
        with self.assertRaisesRegex(ValueError, "40,000-cell"):
            osm.sample_dem_grid(
                object(),
                osm.BBox(42.0, -5.0, 42.1, -4.9),
                rows=201,
                cols=200,
            )

    def test_default_server_model_is_a_real_cached_terrarium_source(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            model = osm.build_elevation_model(dem_cache=temporary)

        self.assertEqual(model.provenance()["type"], "mapzen_terrarium_aws_open_data")

    def test_dem_api_provenance_does_not_expose_local_paths(self) -> None:
        class Elevation:
            def provenance(self):
                return {
                    "type": "test",
                    "path": "/private/elevation.tif",
                    "cache_directory": "/private/cache",
                    "dem_directory": "/private/dem",
                    "zoom": 15,
                }

        self.assertEqual(
            osm.public_dem_provenance(Elevation()),
            {"type": "test", "zoom": 15},
        )

    def test_server_exposes_separate_catastro_building_endpoint(self) -> None:
        handler = inspect.getsource(osm.SemanticRequestHandler.do_GET)
        self.assertIn('"/api/catastro/buildings"', handler)
        self.assertIn("catastro_max_area_m2", handler)
        self.assertIn("geozigzag-catastro-buildings-response-v1", handler)

    def test_static_app_files_are_not_cached(self) -> None:
        handler = partial(
            osm.SemanticRequestHandler,
            directory=str(osm.REPO_ROOT),
        )
        server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            for path in ("/web/index.html", "/web/static/studio.js"):
                with urlopen(f"http://127.0.0.1:{server.server_port}{path}") as response:
                    response.read()
                    self.assertEqual(response.headers.get("Cache-Control"), "no-store")
        finally:
            server.shutdown()
            thread.join()
            server.server_close()

    def test_phase2_recording_routes_use_opaque_ids_and_validate_server_bags(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            bag = root / "incomplete-bag"
            bag.mkdir()
            (bag / "recording_0.db3").write_bytes(b"partial")
            previous_roots = getattr(osm.SemanticRequestHandler, "phase2_bag_roots", None)
            osm.SemanticRequestHandler.phase2_bag_roots = [root]
            handler = partial(osm.SemanticRequestHandler, directory=str(osm.REPO_ROOT))
            server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            base = f"http://127.0.0.1:{server.server_port}"
            try:
                with urlopen(f"{base}/api/phase2/recordings") as response:
                    catalog = json.loads(response.read().decode("utf-8"))
                self.assertEqual(catalog["count"], 1)
                recording = catalog["recordings"][0]
                self.assertEqual(recording["name"], "incomplete-bag")
                self.assertNotIn(str(root), json.dumps(catalog))

                request = Request(
                    f"{base}/api/phase2/recordings/validate",
                    data=json.dumps({"recording_id": recording["recording_id"]}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(request) as response:
                    validation = json.loads(response.read().decode("utf-8"))
                self.assertFalse(validation["valid"])

                bad_request = Request(
                    f"{base}/api/phase2/recordings/validate",
                    data=json.dumps({"path": str(bag)}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with self.assertRaises(HTTPError) as context:
                    urlopen(bad_request)
                self.assertEqual(context.exception.code, 400)
            finally:
                server.shutdown()
                thread.join()
                server.server_close()
                if previous_roots is None:
                    del osm.SemanticRequestHandler.phase2_bag_roots
                else:
                    osm.SemanticRequestHandler.phase2_bag_roots = previous_roots

    def test_phase2_job_routes_reject_client_paths_and_expose_job_state(self) -> None:
        from geozigzag.phase2_jobs import Phase2JobManager
        from geozigzag.phase2_recordings import discover_recordings
        from tests.test_phase2_recordings import _write_rosbag

        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            bag_root = base / "bags"
            _write_rosbag(bag_root / "field-day")
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")
            def command_factory(config_path, bag_path, output_path, experimental_proposal):
                code = (
                    "import pathlib,sys,time,json; p=pathlib.Path(sys.argv[1]); "
                    "p.mkdir(parents=True,exist_ok=False); time.sleep(.5); "
                    "(p/'manifest.json').write_text(json.dumps({'task_id':'test','pipeline_mode':'field_survey','status':'PLAN_READY_EXECUTION_DISABLED'}))"
                )
                return [sys.executable, "-c", code, str(output_path)]

            manager = Phase2JobManager(
                recording_roots=[bag_root],
                artifacts_root=base / "artifacts",
                state_root=base / "jobs",
                configs={"test": config},
                command_factory=command_factory,
            )
            previous_roots = getattr(osm.SemanticRequestHandler, "phase2_bag_roots", None)
            previous_manager = getattr(osm.SemanticRequestHandler, "phase2_job_manager", None)
            osm.SemanticRequestHandler.phase2_bag_roots = [bag_root]
            osm.SemanticRequestHandler.phase2_job_manager = manager
            handler = partial(osm.SemanticRequestHandler, directory=str(osm.REPO_ROOT))
            server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            base_url = f"http://127.0.0.1:{server.server_port}"
            try:
                recording_id = discover_recordings([bag_root])[0]["recording_id"]
                start = Request(
                    f"{base_url}/api/phase2/jobs",
                    data=json.dumps({"recording_id": recording_id, "config_id": "test"}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(start) as response:
                    job = json.loads(response.read().decode("utf-8"))
                self.assertIn(job["status"], {"PENDING", "VALIDATING", "RUNNING"})

                with urlopen(f"{base_url}/api/phase2/jobs") as response:
                    jobs = json.loads(response.read().decode("utf-8"))
                self.assertEqual(jobs["count"], 1)
                with urlopen(f"{base_url}/api/phase2/jobs/{job['job_id']}") as response:
                    detail = json.loads(response.read().decode("utf-8"))
                self.assertEqual(detail["job_id"], job["job_id"])

                bad = Request(
                    f"{base_url}/api/phase2/jobs",
                    data=json.dumps({"recording_id": recording_id, "config_id": "test", "path": "/etc/passwd", "execute": True}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with self.assertRaises(HTTPError) as context:
                    urlopen(bad)
                self.assertEqual(context.exception.code, 400)

                cancel = Request(
                    f"{base_url}/api/phase2/jobs/{job['job_id']}/cancel",
                    data=b"{}",
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(cancel) as response:
                    cancelled = json.loads(response.read().decode("utf-8"))
                self.assertTrue(cancelled["cancel_requested"])
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    final_state = manager.get(job["job_id"])
                    if final_state["status"] in {"CANCELLED", "COMPLETED", "FAILED"}:
                        break
                    time.sleep(0.05)
                self.assertIn(final_state["status"], {"CANCELLED", "COMPLETED", "FAILED"})
            finally:
                server.shutdown()
                thread.join()
                server.server_close()
                if previous_roots is None:
                    del osm.SemanticRequestHandler.phase2_bag_roots
                else:
                    osm.SemanticRequestHandler.phase2_bag_roots = previous_roots
                if previous_manager is None:
                    del osm.SemanticRequestHandler.phase2_job_manager
                else:
                    osm.SemanticRequestHandler.phase2_job_manager = previous_manager


if __name__ == "__main__":
    unittest.main()
