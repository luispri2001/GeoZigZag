"""Synthetic geometry and contact parsing tests for offline clearance evaluation."""
import csv

import numpy as np
import shapely

from experiments.phase3d.clearance_campaign import contacts, disk_stats, footprint_stats


def test_disk_includes_individual_stem_radii():
    poses = np.array([[1., 0., 0., 0.], [2., 2., 0., 0.]])
    stems = np.array([[0.35, 0.], [0.4, 0.]])
    result = disk_stats(poses, stems, np.array([0.01, 0.2]), 0.3)
    assert np.isclose(result['min_gap_m'], -0.1)
    assert result['limiting_plant_index'] == 1
    assert result['samples_below_0_m'] == 1


def test_rotated_asymmetric_polygon_matches_exhaustive():
    rng = np.random.default_rng(42)
    poses = np.column_stack((np.arange(100), rng.normal(size=(100, 2)), rng.uniform(-3, 3, 100)))
    stems = rng.normal(size=(30, 2))
    radii = rng.uniform(0.01, 0.15, 30)
    xy = np.array([[-0.4, -0.1], [0.3, -0.1], [0.3, 0.2], [-0.4, 0.2]])
    poly = shapely.Polygon(xy)
    gaps = []
    for _, x, y, yaw in poses:
        delta = stems - [x, y]
        c, s = np.cos(yaw), np.sin(yaw)
        points = shapely.points(c*delta[:, 0] + s*delta[:, 1], -s*delta[:, 0] + c*delta[:, 1])
        signed = shapely.distance(poly.exterior, points) * np.where(shapely.contains(poly, points), -1, 1)
        gaps.append(np.min(signed-radii))
    result = footprint_stats(poses, stems, radii, xy)
    assert np.isclose(result['min_gap_m'], min(gaps))
    assert result['samples_below_0_m'] == sum(g < 0 for g in gaps)
    assert result['samples_below_margin_m'] == sum(g < 0.05 for g in gaps)


def test_contacts_match_model_names_and_preserve_incomplete_rows(tmp_path):
    path = tmp_path / 'contacts.csv'
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['stamp_ns', 'collision1', 'collision2', 'points'])
        writer.writerows([[1, 'robot::body', 'soil::ground', 1],
                          [2, 'plant_1::stem', 'robot::body', 2],
                          [3, 'robot::body', 'plant_1::stem', 1],
                          [4, '', '', ''],
                          [5, 'robot::body', 'plant_10::stem', 1],
                          [6, 'robot::body', 'plant_1::stem', 1]])
    result = contacts(path, ['plant_1'])
    assert result == dict(records=6, complete_records=5, incomplete_records=1,
                          stem_contact_rows=3, stem_contact_events=2)
