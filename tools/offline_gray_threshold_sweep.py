#!/usr/bin/env python3
"""Compare gray thresholds on identical video frames using production light/PnP code."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / 'yolo_armor_detector/scripts'))
import raw_track_latch as latch  # noqa: E402


def wrap_degrees(value):
    return (np.asarray(value) + 180.0) % 360.0 - 180.0


def pose_metrics(pnp):
    """Depth and range are distinct; yaw describes the board normal, not its bearing."""
    position = np.asarray(pnp['tvec'], dtype=float)
    rotation, _ = cv2.Rodrigues(np.asarray(pnp['rvec'], dtype=float))
    normal = rotation[:, 0]  # Production object plane is x=0.
    return dict(
        z_mm=float(position[2] * 1000.0),
        range_mm=float(np.linalg.norm(position) * 1000.0),
        yaw_deg=math.degrees(math.atan2(normal[0], normal[2])),
        reprojection_px=float(pnp['mean_reprojection_error_px']),
    )


def summarize(rows, threshold, true_z_mm=None, true_range_mm=None, true_yaw_deg=None):
    selected = [row for row in rows if row['threshold'] == threshold]
    valid = [row for row in selected if row['valid']]
    result = dict(threshold=threshold, total=len(selected), ok=len(valid),
                  detection_rate_pct=100.0 * len(valid) / len(selected),
                  pair_frames=sum(row['has_pair'] for row in selected),
                  failure_counts=dict(Counter(row['failure'] for row in selected if not row['valid'])),
                  armor_types=dict(Counter(row['armor_type'] for row in valid)))
    for field in ('h_px', 'z_mm', 'range_mm', 'reprojection_px'):
        values = [row[field] for row in valid]
        result[field + '_mean'] = float(np.mean(values)) if values else None
        result[field + '_std'] = float(np.std(values)) if values else None
    if valid:
        angles = np.asarray([row['yaw_deg'] for row in valid])
        radians = np.deg2rad(angles)
        mean = math.degrees(math.atan2(np.mean(np.sin(radians)), np.mean(np.cos(radians))))
        result['yaw_deg_mean'] = mean
        result['yaw_deg_std'] = float(np.std(wrap_degrees(angles - mean)))
    else:
        result['yaw_deg_mean'] = result['yaw_deg_std'] = None
    for field, truth in (('z_mm', true_z_mm), ('range_mm', true_range_mm)):
        result[field + '_bias'] = (
            result[field + '_mean'] - truth if valid and truth is not None else None)
    result['yaw_deg_bias'] = (
        float(wrap_degrees(result['yaw_deg_mean'] - true_yaw_deg))
        if valid and true_yaw_deg is not None else None)
    ideal = [row['h_ideal_px'] for row in valid if row['h_ideal_px'] is not None]
    result['h_ideal_px'] = float(np.mean(ideal)) if ideal else None
    result['h_delta_px'] = result['h_px_mean'] - result['h_ideal_px'] if ideal else None
    return result


def evaluate_frame(frame, boxes, confidences, processors, frame_index, matrix, distortion,
                   true_z_mm=None, light_height_mm=None):
    # The same YOLO candidate is assessed at every threshold, even if it fails PnP.
    target_index = int(np.argmax(confidences)) if len(boxes) else None
    rows, details = [], []
    for threshold, processor in processors.items():
        results = processor.process_frame(frame.copy(), boxes.copy(), frame_index,
                                          matrix, distortion, confidences.copy())
        result = results[target_index] if target_index is not None else None
        pair = result['pair'] if result is not None else None
        row = dict(frame=frame_index, threshold=threshold, yolo_candidates=len(boxes),
                   candidate_index=target_index, confidence=(float(confidences[target_index])
                   if target_index is not None else None), has_pair=pair is not None,
                   valid=False, failure='no_yolo_candidate', armor_type=None,
                   left_center_x_px=None, right_center_x_px=None, light_center_dx_px=None,
                   h_px=None, z_mm=None, range_mm=None, yaw_deg=None,
                   reprojection_px=None, h_ideal_px=None)
        if result is not None:
            pnp = result['pnp']
            chosen_type = result['latched_type']
            failure = result['failure_reason']
            valid = result['output_valid']
            row.update(valid=bool(valid), failure=failure, armor_type=chosen_type)
            if pair is not None:
                row['left_center_x_px'] = float(pair['left']['center'][0])
                row['right_center_x_px'] = float(pair['right']['center'][0])
                row['light_center_dx_px'] = abs(
                    row['right_center_x_px'] - row['left_center_x_px'])
                row['h_px'] = float((pair['left']['length_px'] + pair['right']['length_px']) / 2.0)
            if valid:
                row.update(pose_metrics(pnp))
                if true_z_mm is not None:
                    height_mm = (light_height_mm if light_height_mm is not None
                                 else latch.LIGHT_GEOMETRY_M[chosen_type][1] * 1000.0)
                    row['h_ideal_px'] = float(matrix[1, 1] * height_mm / true_z_mm)
        rows.append(row)
        details.append(dict(threshold=threshold, selected_candidate=target_index, results=results))
    return rows, details


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def number(value, digits=2):
    return '未提供/无有效解' if value is None else f'{value:.{digits}f}'


def report_text(summary):
    text = [
        '# 同帧灰度阈值对比', '',
        f"视频：{summary['video']}",
        f"帧数：{summary['frames']}；阈值：{summary['thresholds']}；装甲板类型模式：{summary['armor_type_mode']}。", '',
        '| 阈值 | 有效解/总帧 | 检出率 | 灯条均长±标准差 px | Z 均值±标准差 mm | 斜距均值±标准差 mm | 斜距偏差 mm | Yaw 均值±标准差 ° |',
        '|---|---|---|---|---|---|---|---|',
    ]
    for row in summary['statistics']:
        text.append(
            f"| {row['threshold']} | {row['ok']}/{row['total']} | {row['detection_rate_pct']:.1f}% | "
            f"{number(row['h_px_mean'])} ± {number(row['h_px_std'])} | "
            f"{number(row['z_mm_mean'], 1)} ± {number(row['z_mm_std'], 1)} | "
            f"{number(row['range_mm_mean'], 1)} ± {number(row['range_mm_std'], 1)} | "
            f"{number(row['range_mm_bias'], 1)} | "
            f"{number(row['yaw_deg_mean'])} ± {number(row['yaw_deg_std'])} |")
    text += ['', '真值输入：' + json.dumps(summary['ground_truth'], ensure_ascii=False), '',
        '- 每帧只运行一次 YOLO，各档阈值复用相同候选框；各阈值有独立的连续类型锁存状态。',
        '- 每帧选 YOLO 置信度最高的同一个候选；无候选、灯条或 PnP 失败均计入分母。',
        '- 检出率是该候选获得有效 PnP 解的帧比例；不是经过逐帧人工标注核验的召回率。',
        '- 均值和标准差只使用该阈值的有效解；summary.json 另列所有阈值都有效的共同帧统计。标准差使用 ddof=0。',
        '- Z 为相机光轴深度；斜距为 norm(tvec)。卷尺镜头到目标的直线距离只与斜距比较。',
        '- Yaw 来自装甲板模型法向的 atan2(normal.x, normal.z)，正对时为 0°；它不是目标视线方位角。角度统计处理 ±180° 环绕。',
        '- 未提供偏航真值时，不计算 Yaw 系统偏差；“近正对”不等于已精确标定为 0°。',
        '- h_ideal=fy*H/Z 仅在提供光轴 Z 真值时计算，是忽略畸变及俯仰等影响的理想参考，长度差不能单独证明光晕。',
        '- PnP 模型灯条高度使用生产代码的 small=56 mm / large=53 mm；--light-height-mm 只改变理想像素长度参考。',
        '- 输入无亮度增强、无缩放。不同录制片段用于补充观察，阈值的直接对比应在同一片段内进行。', '',
        '失败原因与类型统计：', '']
    for row in summary['statistics']:
        text.append(f"- {row['threshold']}：失败 {row['failure_counts']}；类型 {row['armor_types']}")
    if summary['ground_truth']['z_mm'] is not None or summary['ground_truth']['yaw_deg'] is not None:
        text += ['', '提供真值后的附加误差：', '',
                 '| 阈值 | 理想灯条长度 px | 长度差 Δh px | Z 偏差 mm | Yaw 偏差 ° |',
                 '|---|---|---|---|---|']
        for row in summary['statistics']:
            text.append(f"| {row['threshold']} | {number(row['h_ideal_px'])} | "
                        f"{number(row['h_delta_px'])} | {number(row['z_mm_bias'])} | "
                        f"{number(row['yaw_deg_bias'])} |")
    return '\n'.join(text) + '\n'


def preview_sheet(frame, boxes, details, path):
    if not len(boxes):
        return
    index = details[0]['selected_candidate']
    x1, y1, x2, y2 = latch.expanded_roi(boxes[index], frame.shape[1], frame.shape[0])
    crop = frame[y1:y2, x1:x2]
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    tiles = []
    for detail in details:
        threshold = detail['threshold']
        binary = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY)[1]
        color = crop.copy()
        pair = detail['results'][index]['pair']
        if pair is not None:
            points = np.rint(pair['points_xy'] - [x1, y1]).astype(np.int32)
            cv2.polylines(color, [points], True, (0, 255, 0), 1)
        panel = np.zeros((340, 400, 3), dtype=np.uint8)
        for offset, image in ((35, color), (190, cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR))):
            scale = min(390 / image.shape[1], 140 / image.shape[0])
            resized = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
            panel[offset:offset + resized.shape[0], 5:5 + resized.shape[1]] = resized
        label = f"gray > {threshold}, lights={detail['results'][index]['extraction']['valid_light_count']}"
        cv2.putText(panel, label, (5, 23), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
        tiles.append(panel)
    assert cv2.imwrite(str(path), np.concatenate(tiles, axis=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--video', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--thresholds', type=int, nargs='+', default=[110, 80, 95])
    parser.add_argument('--calibration', type=Path,
                        default=PROJECT / 'hik_camera/config/hikrobot_mv_cs016_10uc.yaml')
    parser.add_argument('--detector-config', type=Path,
                        default=PROJECT / 'auto_aim_bringup/params/yolo_detector_params_v8_frozen_candidate.yaml')
    parser.add_argument('--model', type=Path,
                        default=PROJECT / 'deployment/yolo_v8_gray140_candidate_20260826/model.pt')
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--true-range-mm', type=float)
    parser.add_argument('--true-z-mm', type=float)
    parser.add_argument('--true-yaw-deg', type=float)
    parser.add_argument('--light-height-mm', type=float)
    args = parser.parse_args()
    calibration = yaml.safe_load(args.calibration.read_text())
    matrix = np.asarray(calibration['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
    distortion = np.asarray(calibration['distortion_coefficients']['data'], dtype=np.float64)
    config = yaml.safe_load(args.detector_config.read_text())['yolo_armor_detector']['ros__parameters']
    strategy = {'normalized_dual_pnp_latch': 'normalized_dual_pnp', 'raw_track_latch': 'raw_ratio'}
    processors = {t: latch.RawTrackLatchProcessor(strategy[config['type_strategy']], t)
                  for t in args.thresholds}
    from ultralytics import YOLO
    model = YOLO(str(args.model))
    inference = dict(imgsz=config['imgsz'], conf=config['conf'], iou=config['nms_iou'],
                     max_det=config['max_det'], agnostic_nms=config['agnostic_nms'],
                     device=args.device, verbose=False)
    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise RuntimeError(f'无法打开视频：{args.video}')
    width, height = (int(cap.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
    if (width, height) != (calibration['image_width'], calibration['image_height']):
        raise ValueError('视频尺寸与标定尺寸不同；请提供对应分辨率的标定，禁止直接套用内参。')
    args.output.mkdir(parents=True)
    frame_count = 0
    all_rows = []
    with (args.output / 'candidates.jsonl').open('x') as stream:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            prediction = model.predict(source=frame.copy(), **inference)[0]
            boxes = prediction.boxes.xyxy.cpu().numpy()
            confidences = prediction.boxes.conf.cpu().numpy()
            rows, details = evaluate_frame(frame, boxes, confidences, processors, frame_count,
                matrix, distortion, args.true_z_mm, args.light_height_mm)
            all_rows.extend(rows)
            stream.write(json.dumps(dict(frame=frame_count, boxes=boxes, confidences=confidences,
                thresholds=details), default=json_value, ensure_ascii=False, allow_nan=False)+'\n')
            if frame_count == 100:
                print(f'单帧灯条中心：视频={args.video}，帧索引={frame_count}，'
                      f'原图={width}×{height}（未缩放）', flush=True)
                for row in rows:
                    if row['has_pair']:
                        print(f"  灰度阈值={row['threshold']}，"
                              f"左灯条中心 x={row['left_center_x_px']:.6f} px，"
                              f"右灯条中心 x={row['right_center_x_px']:.6f} px，"
                              f"abs(right.x-left.x)={row['light_center_dx_px']:.6f} px",
                              flush=True)
                    else:
                        print(f"  灰度阈值={row['threshold']}：未提取到灯条对，"
                              f"原因={row['failure']}", flush=True)
                preview_sheet(frame, boxes, details, args.output / 'threshold_preview.png')
            frame_count += 1
            if frame_count % 50 == 0:
                print(f'已处理 {frame_count} 帧，每帧共享 YOLO 候选并运行 {len(processors)} 档灯条/PnP。', flush=True)
    cap.release()
    if not frame_count:
        raise RuntimeError('视频没有可解码帧。')
    truth = dict(range_mm=args.true_range_mm, z_mm=args.true_z_mm, yaw_deg=args.true_yaw_deg)
    summaries = [summarize(all_rows, t, args.true_z_mm, args.true_range_mm, args.true_yaw_deg)
                 for t in processors]
    valid_sets = [{row['frame'] for row in all_rows if row['threshold'] == t and row['valid']}
                  for t in processors]
    common = set.intersection(*valid_sets)
    common_rows = [row for row in all_rows if row['frame'] in common]
    common_stats = ([summarize(common_rows, t, args.true_z_mm, args.true_range_mm, args.true_yaw_deg)
                     for t in processors] if common else [])
    summary = dict(video=str(args.video.resolve()), frames=frame_count, thresholds=list(processors),
        armor_type_mode=config['type_strategy'], ground_truth=truth, camera_matrix=matrix.tolist(),
        distortion=distortion.tolist(), light_geometry_m=latch.LIGHT_GEOMETRY_M,
        inference=inference, statistics=summaries, common_valid_frames=len(common),
        common_frame_statistics=common_stats,
        sha256={str(path.resolve()): hashlib.sha256(path.read_bytes()).hexdigest()
                for path in (args.video, args.model, args.calibration, args.detector_config,
                             Path(latch.__file__), Path(__file__))},
        opencv=cv2.__version__, detector_config=config)
    with (args.output / 'per_frame.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(all_rows[0]))
        writer.writeheader()
        writer.writerows(all_rows)
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2,
                                                       allow_nan=False)+'\n')
    report = report_text(summary)
    (args.output / 'report_zh.md').write_text(report)
    print(report, flush=True)


if __name__ == '__main__':
    main()
