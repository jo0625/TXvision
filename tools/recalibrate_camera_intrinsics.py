#!/usr/bin/env python3
"""Free five-coefficient chessboard calibration and paired production PnP replay."""
from __future__ import annotations

import argparse
import csv
import glob
import hashlib
import json
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[1]
IMAGE_SIZE = (1440, 1080)
PATTERN = (9, 6)
SQUARE_MM = 24.0


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def write_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def object_points():
    points = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    points[:, :2] = np.mgrid[:PATTERN[0], :PATTERN[1]].T.reshape(-1, 2) * SQUARE_MM
    return points


def detect_corners(image):
    if image.shape[:2][::-1] != IMAGE_SIZE:
        raise ValueError(f'Expected native 1440x1080, received {image.shape}')
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(
        gray, PATTERN, cv2.CALIB_CB_NORMALIZE_IMAGE |
        cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    # SB estimates subpixel positions itself; do not replace them with legacy refinements.
    return corners.astype(np.float32) if found else None


def fit_views(points):
    result = cv2.calibrateCameraExtended(
        [object_points()] * len(points), points, IMAGE_SIZE, None, None,
        flags=cv2.CALIB_USE_LU,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-9))
    rms, matrix, distortion, rvecs, tvecs, intrinsic_std, _, per_view = result
    return dict(rms=float(rms), matrix=matrix, distortion=distortion.ravel(),
                rvecs=rvecs, tvecs=tvecs, intrinsic_std=intrinsic_std.ravel(),
                errors=per_view.ravel())


def fit_with_outlier_removal(points):
    active = list(range(len(points)))
    history = []
    while True:
        fit = fit_views([points[i] for i in active])
        errors = fit['errors']
        median = float(np.median(errors))
        mad = float(np.median(np.abs(errors - median)))
        # Reject measured 3-sigma robust outliers only above the user's 0.30 px budget.
        cutoff = max(0.30, median + 3 * 1.4826 * mad)
        removed = [i for i, error in zip(active, errors) if error > cutoff]
        history.append(dict(active=active.copy(), rms=fit['rms'],
                            per_view_rms_px=errors.tolist(), cutoff_px=cutoff,
                            removed=removed))
        if not removed:
            return fit, active, history
        if len(active) - len(removed) < 3:
            raise RuntimeError('Fewer than three views remain after outlier rejection')
        active = [i for i in active if i not in removed]


def quality_checks(fit, principal_tolerance_px):
    k = fit['matrix']
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    return dict(
        finite=bool(np.isfinite(k).all() and np.isfinite(fit['distortion']).all()),
        rms_below_0_30=fit['rms'] < 0.30,
        focal_difference_below_5=bool(abs(fx - fy) < 5.0),
        positive_focal=bool(fx > 0 and fy > 0),
        principal_within_user_tolerance=bool(
            abs(cx - 720) <= principal_tolerance_px and
            abs(cy - 540) <= principal_tolerance_px))


def camera_yaml(fit, alpha):
    k, d = fit['matrix'], fit['distortion']
    optimal, roi = cv2.getOptimalNewCameraMatrix(k, d, IMAGE_SIZE, alpha, IMAGE_SIZE)
    projection = np.zeros((3, 4))
    projection[:, :3] = optimal
    def block(array):
        return dict(rows=array.shape[0], cols=array.shape[1], data=array.ravel().tolist())
    payload = dict(image_width=1440, image_height=1080,
                   camera_name='hikrobot_mv_cs016_10uc',
                   camera_matrix=block(k), distortion_model='plumb_bob',
                   distortion_coefficients=block(d.reshape(1, 5)),
                   rectification_matrix=block(np.eye(3)),
                   projection_matrix=block(projection))
    return payload, [int(x) for x in roi]


def deploy_calibration(payload, checks, target):
    if not all(checks.values()):
        raise ValueError(f'Calibration rejected; configuration was not written: {checks}')
    backup = target.with_suffix(target.suffix + '.bak')
    if not backup.exists():
        shutil.copy2(target, backup)
    temporary = target.with_suffix(target.suffix + '.tmp')
    temporary.write_text(yaml.safe_dump(payload, sort_keys=False))
    temporary.replace(target)


def calibrate(args):
    cv2.setNumThreads(2)
    paths = sorted({Path(path).resolve() for pattern in args.images
                    for path in glob.glob(pattern, recursive=True)})
    if not paths:
        raise ValueError('No images matched --images')
    args.output.mkdir(parents=True, exist_ok=False)
    rows, points, images = [], [], []
    for index, path in enumerate(paths):
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f'Cannot decode {path}')
        corners = detect_corners(image)
        rows.append(dict(image=str(path), sha256=sha256(path), detected=corners is not None,
                         accepted=False, rms_px=None))
        if corners is not None:
            points.append(corners)
            images.append(index)
        print(f'[{index + 1}/{len(paths)}] {path}: '
              f'{"54 corners" if corners is not None else "detection failed, excluded"}', flush=True)
    if len(points) < 3:
        raise ValueError('At least three detected planar views are required by calibration')
    fit, active, history = fit_with_outlier_removal(points)
    for iteration in history:
        for point_index, error in zip(iteration['active'], iteration['per_view_rms_px']):
            rows[images[point_index]]['rms_px'] = error
    for point_index in active:
        rows[images[point_index]]['accepted'] = True
    checks = quality_checks(fit, args.principal_tolerance_px)
    payload, roi = camera_yaml(fit, args.alpha)
    candidate = args.output / 'camera_info.candidate.yaml'
    candidate.write_text(yaml.safe_dump(payload, sort_keys=False))
    k = fit['matrix']
    tilts = [float(np.degrees(np.arccos(np.clip(abs(cv2.Rodrigues(r)[0][2, 2]), 0, 1))))
             for r in fit['rvecs']]
    report = dict(image_globs=args.images, board_inner_corners=list(PATTERN),
                  square_mm=SQUARE_MM, image_size=list(IMAGE_SIZE),
                  corner_method='findChessboardCornersSB NORMALIZE_IMAGE EXHAUSTIVE ACCURACY',
                  fit='free K and k1,k2,p1,p2,k3; no focal/aspect/principal priors',
                  opencv=cv2.__version__, total=len(paths), detected=len(points),
                  accepted=len(active), rms_px=fit['rms'],
                  camera_matrix=k.tolist(), distortion=fit['distortion'].tolist(),
                  focal_difference_px=float(abs(k[0, 0] - k[1, 1])),
                  focal_mm_at_3_45um=[float(k[0, 0] * .00345), float(k[1, 1] * .00345)],
                  principal_offset_px=[float(k[0, 2] - 720), float(k[1, 2] - 540)],
                  principal_tolerance_px=args.principal_tolerance_px,
                  intrinsic_std=fit['intrinsic_std'].tolist(),
                  board_tilt_degrees_min_median_max=np.percentile(tilts, [0, 50, 100]).tolist(),
                  optimal_matrix_alpha=args.alpha, optimal_matrix_valid_roi=roi,
                  checks=checks, passed=all(checks.values()), iterations=history,
                  deployment_target=str(args.target.resolve()), deployed=False,
                  source_script_sha256=sha256(__file__))
    np.savez_compressed(args.output / 'corners.npz',
                        corners=np.asarray(points), accepted_indices=np.asarray(active),
                        images=np.asarray([rows[i]['image'] for i in images]))
    write_csv(args.output / 'per_view.csv', rows)
    # A small contact sheet records frame coverage without modifying calibration images.
    tiles = []
    for point_index in active:
        image = cv2.imread(rows[images[point_index]]['image'])
        cv2.drawChessboardCorners(image, PATTERN, points[point_index], True)
        tile = cv2.resize(image, (288, 216))
        cv2.putText(tile, Path(rows[images[point_index]]['image']).parent.name,
                    (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 255, 0), 1)
        tiles.append(tile)
    while len(tiles) % 8:
        tiles.append(np.zeros_like(tiles[0]))
    sheet = np.concatenate([np.concatenate(tiles[i:i+8], axis=1)
                            for i in range(0, len(tiles), 8)], axis=0)
    if not cv2.imwrite(str(args.output / 'coverage.jpg'), sheet):
        raise RuntimeError('Cannot write coverage contact sheet')
    if args.deploy:
        deploy_calibration(payload, checks, args.target)
        report['deployed'] = True
        report['deployed_sha256'] = sha256(args.target)
    dump_json(args.output / 'calibration_report.json', report)
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    return 0 if report['passed'] else 2


def number(value):
    return '无有效解' if value is None else f'{value:.3f}'


def replay(args):
    sys.path.insert(0, str(PROJECT / 'tools'))
    import offline_gray_threshold_sweep as sweep
    from ultralytics import YOLO
    cv2.setNumThreads(2)
    args.output.mkdir(parents=True, exist_ok=False)
    config = yaml.safe_load(args.detector_config.read_text())['yolo_armor_detector']['ros__parameters']
    strategy = {'normalized_dual_pnp_latch': 'normalized_dual_pnp', 'raw_track_latch': 'raw_ratio'}
    calibrations = {}
    calibration_paths = dict(before=args.before, after=args.after)
    calibration_paths.update({label: Path(path) for label, path in args.additional_calibration})
    for label, path in calibration_paths.items():
        data = yaml.safe_load(path.read_text())
        if (data['image_width'], data['image_height']) != IMAGE_SIZE:
            raise ValueError('Calibration must be 1440x1080')
        calibrations[label] = (np.asarray(data['camera_matrix']['data']).reshape(3, 3),
                               np.asarray(data['distortion_coefficients']['data']))
    model = YOLO(str(args.model))
    inference = dict(imgsz=config['imgsz'], conf=config['conf'], iou=config['nms_iou'],
                     max_det=config['max_det'], agnostic_nms=config['agnostic_nms'],
                     device='cpu', verbose=False)
    summaries, all_rows = [], []
    if len(args.videos) != len(args.ranges_mm):
        raise ValueError('Each video requires one --ranges-mm reference')
    for video_index, (video, truth) in enumerate(zip(args.videos, args.ranges_mm)):
        processors = {label: {95: sweep.latch.RawTrackLatchProcessor(strategy[config['type_strategy']], 95)}
                      for label in calibrations}
        cap = cv2.VideoCapture(str(video))
        if not cap.isOpened():
            raise ValueError(f'Cannot open {video}')
        size = tuple(int(cap.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
        if size != IMAGE_SIZE:
            raise ValueError(f'Video must be native 1440x1080, received {size}')
        per_stage = {label: [] for label in calibrations}
        frame_index = 0
        with (args.output / f'video_{video_index}_candidates.jsonl').open('w') as stream:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                prediction = model.predict(source=frame, **inference)[0]
                boxes = prediction.boxes.xyxy.cpu().numpy()
                confidence = prediction.boxes.conf.cpu().numpy()
                detail = {}
                for label, (matrix, distortion) in calibrations.items():
                    rows, detail[label] = sweep.evaluate_frame(
                        frame, boxes, confidence, processors[label], frame_index,
                        matrix, distortion)
                    per_stage[label].extend(rows)
                    all_rows.extend([dict(video_index=video_index, stage=label, **row) for row in rows])
                stream.write(json.dumps(dict(frame=frame_index, boxes=boxes,
                    confidences=confidence, results=detail), default=sweep.json_value,
                    allow_nan=False) + '\n')
                frame_index += 1
                if frame_index % 50 == 0:
                    print(f'{video.name}: {frame_index} frames; shared YOLO, gray=95', flush=True)
        cap.release()
        if not frame_index:
            raise ValueError('Video contained no decoded frames')
        common = set.intersection(*[{r['frame'] for r in rows if r['valid']}
                                    for rows in per_stage.values()])
        stats = {label: sweep.summarize(rows, 95, true_range_mm=truth)
                 for label, rows in per_stage.items()}
        common_stats = {label: sweep.summarize([r for r in rows if r['frame'] in common],
                        95, true_range_mm=truth) for label, rows in per_stage.items()} if common else {}
        summaries.append(dict(video=str(video.resolve()), reference_range_mm=truth,
                              frames=frame_index, statistics=stats,
                              common_valid_frames=len(common), common_statistics=common_stats,
                              sha256=sha256(video)))
    result = dict(threshold=95, range_definition='1000*norm(tvec), camera optical center to armor',
                  std_definition='population standard deviation, ddof=0',
                  videos=summaries, opencv=cv2.__version__, inference=inference,
                  calibrations={label: dict(path=str(path.resolve()), sha256=sha256(path))
                                for label, path in calibration_paths.items()},
                  model_sha256=sha256(args.model), detector_config_sha256=sha256(args.detector_config),
                  geometry_m=sweep.latch.LIGHT_GEOMETRY_M,
                  production_pnp_sha256=sha256(sweep.latch.__file__))
    if len(summaries) == 2:
        result['distance_increment_mm'] = {
            label: summaries[1]['statistics'][label]['range_mm_mean'] -
                   summaries[0]['statistics'][label]['range_mm_mean']
            if all(s['statistics'][label]['ok'] for s in summaries) else None
            for label in calibrations}
    write_csv(args.output / 'per_frame.csv', all_rows)
    dump_json(args.output / 'comparison.json', result)
    text = ['# 内参更新前后 PnP 回放', '',
            '原始 1440×1080 无损录像；同帧共享 YOLO 候选；灰度阈值 95。', '',
            '| 参考斜距 mm | 配置 | 有效帧 | PnP 均值 mm | 标准差 mm | 偏差 mm |',
            '|---|---|---|---|---|---|']
    for video in summaries:
        for label, stats in video['statistics'].items():
            text.append(f"| {video['reference_range_mm']:.0f} | {label} | {stats['ok']}/{stats['total']} | "
                        f"{number(stats['range_mm_mean'])} | {number(stats['range_mm_std'])} | {number(stats['range_mm_bias'])} |")
    if 'distance_increment_mm' in result:
        text += ['', f"两段均值增量：{result['distance_increment_mm']} mm；参考增量 1000 mm。"]
    text += ['', '距离为相机光心斜距 norm(tvec)，不是光轴 Z 或枪口距离。标准差 ddof=0。',
             '焦距和畸变全部来自棋盘标定，没有用距离参考修正焦距或装甲板模型。',
             '逐帧结果包含所有成功和失败帧；共同有效帧统计见 comparison.json。']
    (args.output / 'report_zh.md').write_text('\n'.join(text) + '\n')
    print('\n'.join(text), flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    cal = sub.add_parser('calibrate')
    cal.add_argument('--images', nargs='+', required=True, help='Quoted glob patterns for raw images')
    cal.add_argument('--output', type=Path, required=True)
    cal.add_argument('--principal-tolerance-px', type=float, required=True,
                     help='User-confirmed maximum offset from (720,540) on each axis')
    cal.add_argument('--alpha', type=float, default=0.0)
    cal.add_argument('--target', type=Path, default=PROJECT / 'hik_camera/config/hikrobot_mv_cs016_10uc.yaml')
    cal.add_argument('--deploy', action='store_true')
    cal.set_defaults(function=calibrate)
    rep = sub.add_parser('replay')
    rep.add_argument('--videos', type=Path, nargs='+', required=True)
    rep.add_argument('--ranges-mm', type=float, nargs='+', required=True)
    rep.add_argument('--before', type=Path, required=True)
    rep.add_argument('--after', type=Path, required=True)
    rep.add_argument('--additional-calibration', nargs=2, action='append', default=[],
                     metavar=('LABEL', 'YAML'), help='Evaluate another K/D on the same frames')
    rep.add_argument('--output', type=Path, required=True)
    rep.add_argument('--detector-config', type=Path,
                     default=PROJECT / 'auto_aim_bringup/params/yolo_detector_params_v8_frozen_candidate.yaml')
    rep.add_argument('--model', type=Path,
                     default=PROJECT / 'deployment/yolo_v8_gray140_candidate_20260826/model.pt')
    rep.set_defaults(function=replay)
    args = parser.parse_args()
    return args.function(args)


if __name__ == '__main__':
    raise SystemExit(main())
