"""Regression checks for unconstrained intrinsic geometry and deployment criteria."""
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import recalibrate_camera_intrinsics as calibration


@pytest.fixture(scope='module')
def synthetic_views():
    cv2.setNumThreads(1)
    matrix = np.array([[1950., 0., 718.], [0., 1952., 541.], [0., 0., 1.]])
    distortion = np.array([-.08, .10, .0005, -.0003, -.05])
    rng = np.random.default_rng(67)
    views = []
    for i in range(18):
        rotation = np.array([-.6 + .24 * (i % 6), -.5 + .5 * (i // 6), .06 * (i % 3)])
        translation = np.array([-240. + 65 * (i % 6), -180. + 80 * (i // 6), 900. + 70 * (i % 4)])
        corners = cv2.projectPoints(calibration.object_points(), rotation, translation,
                                    matrix, distortion)[0]
        views.append((corners + rng.normal(0, .02, corners.shape)).astype(np.float32))
    return matrix, distortion, views


def test_free_calibration_recovers_physical_geometry(synthetic_views):
    matrix, _, views = synthetic_views
    fit, accepted, _ = calibration.fit_with_outlier_removal(views)
    assert accepted == list(range(18))
    assert fit['rms'] < .04
    assert fit['matrix'][0, 0] == pytest.approx(matrix[0, 0], abs=2.)
    assert fit['matrix'][1, 1] == pytest.approx(matrix[1, 1], abs=2.)
    assert np.max(np.abs(fit['matrix'][:2, 2] - matrix[:2, 2])) < 2.
    assert all(calibration.quality_checks(fit, 70).values())


def test_bad_view_is_removed_by_reprojection_error(synthetic_views):
    _, _, original = synthetic_views
    views = [p.copy() for p in original]
    views[7] += np.random.default_rng(12).normal(0, 4, views[7].shape).astype(np.float32)
    fit, accepted, history = calibration.fit_with_outlier_removal(views)
    assert 7 not in accepted
    assert len(accepted) == 17
    assert history[0]['removed'] == [7]
    assert fit['rms'] < .04


@pytest.mark.parametrize('rms,fx,fy,cx,passed', [
    (.2999, 1950., 1954.999, 650., True),
    (.3000, 1950., 1952., 720., False),
    (.1, 1950., 1955., 720., False),
    (.1, 1849.999, 1852., 720., True),
    (.1, 2100.001, 2098., 720., True),
    (.1, 0., 2., 720., False),
    (.1, 1950., 1952., 649.999, False),
])
def test_user_quality_limits_are_enforced(rms, fx, fy, cx, passed):
    fit = dict(rms=rms, matrix=np.array([[fx, 0., cx], [0., fy, 540.], [0., 0., 1.]]),
               distortion=np.zeros(5))
    assert all(calibration.quality_checks(fit, 70).values()) == passed


def test_ros_yaml_preserves_raw_K_and_rectifies_only_projection(synthetic_views):
    matrix, distortion, _ = synthetic_views
    payload, _ = calibration.camera_yaml(dict(matrix=matrix, distortion=distortion), 0.)
    data = yaml.safe_load(yaml.safe_dump(payload))
    assert (data['image_width'], data['image_height']) == (1440, 1080)
    assert data['camera_name'] == 'hikrobot_mv_cs016_10uc'
    assert data['distortion_model'] == 'plumb_bob'
    for name, size in [('camera_matrix', (3, 3)), ('distortion_coefficients', (1, 5)),
                       ('rectification_matrix', (3, 3)), ('projection_matrix', (3, 4))]:
        block = data[name]
        assert (block['rows'], block['cols']) == size
        assert len(block['data']) == size[0] * size[1]
    np.testing.assert_equal(np.array(data['camera_matrix']['data']).reshape(3, 3), matrix)
    np.testing.assert_equal(data['distortion_coefficients']['data'], distortion)
    np.testing.assert_equal(np.array(data['rectification_matrix']['data']).reshape(3, 3), np.eye(3))
    expected, _ = cv2.getOptimalNewCameraMatrix(matrix, distortion, (1440, 1080), 0., (1440, 1080))
    projection = np.array(data['projection_matrix']['data']).reshape(3, 4)
    np.testing.assert_equal(projection[:, :3], expected)
    np.testing.assert_equal(projection[:, 3], np.zeros(3))


def test_failed_quality_does_not_overwrite_config_or_backup(tmp_path):
    target = tmp_path / 'camera_info.yaml'
    target.write_text('original calibration\n')
    with pytest.raises(ValueError, match='rejected'):
        calibration.deploy_calibration({}, {'rms': False}, target)
    assert target.read_text() == 'original calibration\n'
    assert not target.with_suffix('.yaml.bak').exists()


def test_deployment_preserves_original_backup_across_updates(tmp_path, synthetic_views):
    target = tmp_path / 'camera_info.yaml'
    target.write_text('original calibration\n')
    matrix, distortion, _ = synthetic_views
    payload, _ = calibration.camera_yaml(dict(matrix=matrix, distortion=distortion), 0.)
    calibration.deploy_calibration(payload, {'passed': True}, target)
    calibration.deploy_calibration(payload, {'passed': True}, target)
    assert target.with_suffix('.yaml.bak').read_text() == 'original calibration\n'
    assert yaml.safe_load(target.read_text()) == payload


def test_resized_image_cannot_enter_native_calibration():
    with pytest.raises(ValueError, match='native 1440x1080'):
        calibration.detect_corners(np.zeros((540, 720, 3), np.uint8))
