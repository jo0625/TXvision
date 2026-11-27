"""Check measurement definitions and fair comparisons for the offline threshold sweep."""
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import offline_gray_threshold_sweep as sweep


def row(threshold=110, frame=0, valid=True, yaw=0.0):
    return dict(threshold=threshold, frame=frame, valid=valid, has_pair=valid,
                failure='' if valid else 'no_yolo_candidate', armor_type='small',
                h_px=40.0, z_mm=2000.0, range_mm=2100.0, yaw_deg=yaw,
                reprojection_px=.1, h_ideal_px=None)


def test_pose_reports_depth_range_and_plane_yaw_separately():
    yaw = np.deg2rad(23.0)
    optical_y_rotation = np.array([[np.cos(yaw), 0, np.sin(yaw)], [0, 1, 0],
                                    [-np.sin(yaw), 0, np.cos(yaw)]])
    facing_rotation = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])
    rvec, _ = cv2.Rodrigues(optical_y_rotation @ facing_rotation)
    tvec = np.array([.4, .1, 2.0])
    matrix = np.array([[1740., 0., 696.], [0., 1740., 548.], [0., 0., 1.]])
    image, _ = cv2.projectPoints(sweep.latch._object_points('small'), rvec, tvec,
                                  matrix, np.zeros(5))
    semantic_points = image.reshape(4, 2)[[1, 0, 3, 2]]
    pnp = sweep.latch.solve_light_pnp(semantic_points, 'small', matrix, np.zeros(5))
    assert pnp['valid']
    measured = sweep.pose_metrics(pnp)
    assert measured['z_mm'] == pytest.approx(2000.0, abs=.02)
    assert measured['range_mm'] == pytest.approx(np.linalg.norm(tvec) * 1000, abs=.02)
    assert measured['yaw_deg'] == pytest.approx(23.0, abs=.02)


def test_angles_wrap_and_missing_truth_stays_missing():
    rows = [row(frame=0, yaw=179.), row(frame=1, yaw=-179.)]
    stats = sweep.summarize(rows, 110, true_range_mm=2100, true_yaw_deg=180.)
    assert stats['yaw_deg_std'] == pytest.approx(1.)
    assert stats['yaw_deg_bias'] == pytest.approx(0.)
    assert stats['range_mm_bias'] == pytest.approx(0.)
    assert stats['z_mm_bias'] is None
    assert stats['h_delta_px'] is None
    assert sweep.summarize(rows, 110)['yaw_deg_bias'] is None


def test_failures_remain_in_denominator_and_zero_success_has_no_statistics():
    rows = [row(frame=0), row(frame=1, valid=False), row(frame=2, threshold=200, valid=False)]
    assert sweep.summarize(rows, 110)['detection_rate_pct'] == 50.
    failed = sweep.summarize(rows, 200, true_range_mm=2100.)
    assert failed['detection_rate_pct'] == 0.
    assert failed['range_mm_bias'] is None
    assert failed['yaw_deg_mean'] is None
    assert failed['failure_counts'] == {'no_yolo_candidate': 1}


def test_thresholds_share_candidate_selection_and_do_not_modify_other_inputs():
    observed = []

    class Processor:
        def __init__(self, valid):
            self.valid = valid

        def process_frame(self, image, boxes, frame_index, matrix, distortion, confidences):
            observed.append((int(image[0, 0, 0]), float(boxes[0, 0]), float(confidences[0])))
            image[:] = 255
            boxes[:] = 0
            confidences[:] = 0
            return [dict(pair=None, pnp=None, latched_type=None, output_valid=self.valid,
                         failure_reason='first_candidate_failed'),
                    dict(pair=None, pnp=None, latched_type=None, output_valid=False,
                         failure_reason='other_candidate')]

    image = np.full((10, 10, 3), 17, dtype=np.uint8)
    boxes = np.array([[1., 2., 5., 8.], [2., 3., 6., 9.]])
    confidences = np.array([.9, .5])
    rows, _ = sweep.evaluate_frame(image, boxes, confidences,
        {110: Processor(False), 140: Processor(False)}, 0, np.eye(3), np.zeros(5))
    assert observed == [(17, 1., .9), (17, 1., .9)]
    assert [r['candidate_index'] for r in rows] == [0, 0]
    assert not any(r['valid'] for r in rows)
    assert np.all(image == 17)
    assert boxes[0, 0] == 1.
    assert confidences[0] == .9


def test_no_yolo_candidate_still_counts_one_frame_at_each_threshold():
    processors = {t: sweep.latch.RawTrackLatchProcessor('normalized_dual_pnp', t)
                  for t in (110, 140, 170, 200)}
    rows, _ = sweep.evaluate_frame(np.zeros((20, 20, 3), np.uint8), np.empty((0, 4)),
        np.empty(0), processors, 0, np.eye(3), np.zeros(5))
    assert len(rows) == 4
    assert all(not r['valid'] and r['failure'] == 'no_yolo_candidate' for r in rows)
