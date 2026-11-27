#!/usr/bin/env python3
"""Native MVS chessboard capture with a desktop preview and measured pose diversity."""
from __future__ import annotations

import argparse
from ctypes import POINTER, c_ubyte, cast
from datetime import datetime
import json
from pathlib import Path
import signal
import sys
import threading
import time
import tkinter as tk

import cv2
import numpy as np
from PIL import Image, ImageTk
import yaml

from recalibrate_camera_intrinsics import IMAGE_SIZE, PATTERN, object_points

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'vendor/MVS/Samples/64/Python/MvImport'))
from MvCameraControl_class import (MvCamera, MV_CC_DEVICE_INFO_LIST, MV_CC_DEVICE_INFO,
                                 MV_USB_DEVICE, MV_ACCESS_Exclusive, MV_FRAME_OUT_INFO_EX,
                                 MVCC_FLOATVALUE, MVCC_INTVALUE_EX)


def require(code, operation):
    if code:
        raise RuntimeError(f'{operation}: SDK error 0x{code:08x}')


def read_int(camera, name):
    value = MVCC_INTVALUE_EX()
    require(camera.MV_CC_GetIntValueEx(name, value), f'get {name}')
    return int(value.nCurValue)


def read_float(camera, name):
    value = MVCC_FLOATVALUE()
    require(camera.MV_CC_GetFloatValue(name, value), f'get {name}')
    return float(value.fCurValue)


def normal_angle(a, b):
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1, 1))))


def is_distinct(center, normal, saved):
    return all(np.linalg.norm(center - np.asarray(view['center_px'])) > 70 or
               normal_angle(normal, np.asarray(view['normal'])) > 6 for view in saved)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=180.)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'frames').mkdir()
    cv2.setNumThreads(2)
    config = yaml.safe_load((ROOT / 'rm_auto_aim/hik_camera/config/hikrobot_mv_cs016_10uc.yaml').read_text())
    matrix = np.array(config['camera_matrix']['data']).reshape(3, 3)
    distortion = np.array(config['distortion_coefficients']['data'])
    root = tk.Tk()
    root.title('LIVE CALIBRATION — Hikrobot MV-CS016-10UC — 9x6 / 24mm')
    root.geometry('1440x1280+60+30')
    root.configure(bg='#101820')
    root.attributes('-topmost', True)
    labels = []
    for text, size, color in [('9×6 棋盘格：正在打开相机…', 28, '#ffde59'),
                              ('Tilt: --.- deg     Saved: 0 / 24     High-Tilt (>=25°): 0 / 12', 26, '#ffffff'),
                              ('请慢移并停稳 0.3 秒自动抓拍；左倾 / 右倾 / 上仰 / 下俯 25°~45°，覆盖四角', 20, '#ffffff'),
                              ('q / ESC 结束；原图 1440×1080；临时曝光 11000 us；结束恢复 3000 us', 18, '#90caf9')]:
        label = tk.Label(root, text=text, font=('Noto Sans CJK SC', size, 'bold'),
                         fg=color, bg='#101820')
        label.pack()
        labels.append(label)
    picture = tk.Label(root, bg='black')
    picture.pack()
    root.update()
    stop = threading.Event()
    done = threading.Event()
    latest = {}
    errors = []
    saved = []
    manifest = dict(started=datetime.now().isoformat(), image_size=list(IMAGE_SIZE),
                    board_inner_corners=list(PATTERN), square_mm=24., exposure_capture_us=11000.,
                    rules=dict(stable_frames=3, displacement_px=1.5, hold_seconds=.3,
                               center_distance_px=70, normal_distance_deg=6, interval_seconds=.8),
                    samples=saved)
    root.bind('<Escape>', lambda event: stop.set())
    root.bind('q', lambda event: stop.set())
    root.protocol('WM_DELETE_WINDOW', stop.set)
    signal.signal(signal.SIGTERM, lambda signum, frame: stop.set())
    signal.signal(signal.SIGINT, lambda signum, frame: stop.set())

    def persist():
        (args.output / 'capture.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')

    def capture():
        camera = MvCamera()
        opened = grabbing = initialized = created = False
        try:
            require(MvCamera.MV_CC_Initialize(), 'initialize')
            initialized = True
            devices = MV_CC_DEVICE_INFO_LIST()
            require(MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE, devices), 'enumerate')
            selected = None
            for i in range(devices.nDeviceNum):
                device = cast(devices.pDeviceInfo[i], POINTER(MV_CC_DEVICE_INFO)).contents
                serial = bytes(device.SpecialInfo.stUsb3VInfo.chSerialNumber).split(b'\0')[0].decode()
                if serial == 'DA8541046':
                    selected = device
                    break
            if selected is None:
                raise RuntimeError('MV-CS016-10UC serial DA8541046 was not enumerated')
            require(camera.MV_CC_CreateHandle(selected), 'create handle')
            created = True
            require(camera.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0), 'open exclusive')
            opened = True
            manifest['exposure_before_us'] = read_float(camera, 'ExposureTime')
            for name, value in [('TriggerMode', 0), ('ExposureAuto', 0)]:
                require(camera.MV_CC_SetEnumValue(name, value), f'set {name}')
            # Full sensor dimensions with zero ROI offsets; never resize saved data.
            for name, value in [('OffsetX', 0), ('OffsetY', 0), ('Width', 1440), ('Height', 1080)]:
                require(camera.MV_CC_SetIntValue(name, value), f'set {name}')
            require(camera.MV_CC_SetFloatValue('ExposureTime', 11000.), 'set capture exposure')
            manifest['camera_configuration'] = {name: read_int(camera, name)
                                                for name in ['Width', 'Height', 'OffsetX', 'OffsetY']}
            manifest['exposure_capture_readback_us'] = read_float(camera, 'ExposureTime')
            manifest['gain_db'] = read_float(camera, 'Gain')
            require(camera.MV_CC_SetGrabStrategy(1), 'latest image strategy')
            require(camera.MV_CC_StartGrabbing(), 'start grabbing')
            grabbing = True
            print('PREVIEW_OPEN camera exclusive, 1440x1080, exposure 11000 us', flush=True)
            started = time.monotonic()
            deadline = started + args.seconds
            previous = None
            stable_since = None
            stable_frames = 0
            last_save = -float('inf')
            buffer = (c_ubyte * (1440 * 1080 * 3))()
            info = MV_FRAME_OUT_INFO_EX()
            last_heartbeat = started
            while not stop.is_set() and time.monotonic() < deadline:
                require(camera.MV_CC_GetImageForBGR(buffer, len(buffer), info, 1000), 'get BGR frame')
                if (info.nWidth, info.nHeight) != IMAGE_SIZE:
                    raise RuntimeError(f'Non-native image {info.nWidth}x{info.nHeight}')
                image = np.ctypeslib.as_array(buffer).reshape(1080, 1440, 3).copy()
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                found, corners = cv2.findChessboardCorners(
                    gray, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE |
                    cv2.CALIB_CB_FAST_CHECK)
                now = time.monotonic()
                high = sum(view['tilt_deg'] >= 25 for view in saved)
                tilt = None
                message = '请对准完整 9×6 棋盘格，耐心等待检测'
                movement = None
                if found:
                    corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                              (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, .01))
                    if previous is not None:
                        if np.linalg.norm(corners[::-1] - previous) < np.linalg.norm(corners - previous):
                            corners = corners[::-1].copy()
                        movement = float(np.linalg.norm(corners - previous, axis=2).mean())
                    if previous is not None and movement < 1.5:
                        stable_frames += 1
                    else:
                        stable_frames = 1
                        stable_since = now
                    previous = corners.copy()
                    ok, rotation, translation = cv2.solvePnP(object_points(), corners, matrix, distortion)
                    if not ok:
                        raise RuntimeError('Complete chessboard solvePnP failed')
                    normal = cv2.Rodrigues(rotation)[0][:, 2]
                    if normal[2] < 0:
                        normal = -normal
                    tilt = normal_angle(normal, np.array([0., 0., 1.]))
                    center = corners.reshape(-1, 2).mean(axis=0)
                    distinct = is_distinct(center, normal, saved)
                    stable = stable_frames >= 3 and now - stable_since >= .3
                    # Reserve twelve slots for the explicitly requested high-tilt views.
                    slot_available = tilt >= 25 or len(saved) - high < 12
                    message = ('停稳中…' if not stable else '请移动 >70px 或改变倾角 >6°' if not distinct
                               else '请继续倾斜到 ≥25°' if not slot_available else '已停稳，自动抓拍')
                    if stable and distinct and slot_available and now - last_save >= .8:
                        path = args.output / 'frames' / f'frame_{len(saved) + 1:02d}.png'
                        if not cv2.imwrite(str(path), image, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                            raise RuntimeError(f'Failed to save {path}')
                        saved.append(dict(image=str(path.resolve()), tilt_deg=tilt, center_px=center.tolist(),
                                          normal=normal.tolist(), elapsed_seconds=now-started,
                                          stable_frames=stable_frames, stable_seconds=now-stable_since,
                                          mean_corner_displacement_px=movement, frame_number=int(info.nFrameNum)))
                        last_save = now
                        high = sum(view['tilt_deg'] >= 25 for view in saved)
                        persist()
                        print(f'SAVED {len(saved)}/24 high={high}/12 tilt={tilt:.1f} {path}', flush=True)
                    cv2.drawChessboardCorners(image, PATTERN, corners, True)
                else:
                    previous = None
                    stable_frames = 0
                latest.update(image=image, found=found, tilt=tilt, high=high,
                              message=message, remaining=max(0, deadline-now))
                if now - last_heartbeat >= 10:
                    print(f'STATUS saved={len(saved)} high={high} detected={found} tilt={tilt} remaining={deadline-now:.0f}s', flush=True)
                    last_heartbeat = now
                if len(saved) >= 24 and high >= 12:
                    manifest['end_reason'] = 'target_reached'
                    break
            else:
                manifest['end_reason'] = 'user_stop' if stop.is_set() else '180_second_timeout'
            manifest['duration_seconds'] = time.monotonic() - started
        except Exception as error:
            errors.append(error)
            manifest['error'] = repr(error)
            raise
        finally:
            if opened:
                if grabbing:
                    require(camera.MV_CC_StopGrabbing(), 'stop grabbing')
                require(camera.MV_CC_SetFloatValue('ExposureTime', 3000.), 'restore exposure')
                manifest['exposure_restored_us'] = read_float(camera, 'ExposureTime')
                print(f"EXPOSURE_RESTORED {manifest['exposure_restored_us']} us", flush=True)
                require(camera.MV_CC_CloseDevice(), 'close camera')
            if created:
                require(camera.MV_CC_DestroyHandle(), 'destroy handle')
            if initialized:
                require(MvCamera.MV_CC_Finalize(), 'finalize')
            manifest['saved_count'] = len(saved)
            manifest['high_tilt_count'] = sum(view['tilt_deg'] >= 25 for view in saved)
            manifest['finished'] = datetime.now().isoformat()
            persist()
            done.set()

    worker = threading.Thread(target=capture, daemon=False)
    worker.start()

    def update():
        if 'image' in latest:
            view = latest.copy()
            tilt = view['tilt']
            color = '#69f0ae' if tilt is not None and tilt >= 25 else '#ffde59'
            labels[0].config(text=f"9×6 棋盘格：{'已检测 54 角点' if view['found'] else '未完整检测'}  |  {view['message']}", fg=color)
            labels[1].config(text=f"Tilt: {tilt:.1f} deg" if tilt is not None else 'Tilt: --.- deg', fg=color)
            labels[1].config(text=labels[1].cget('text') + f"     Saved: {len(saved)} / 24     High-Tilt (>=25°): {view['high']} / 12")
            labels[3].config(text=f"剩余 {view['remaining']:.0f}s | q / ESC 结束 | 原图 1440×1080 | 曝光 11000 us，结束恢复 3000 us")
            # The displayed and saved images both retain native sensor dimensions.
            picture.image = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(view['image'], cv2.COLOR_BGR2RGB)))
            picture.config(image=picture.image)
        if done.is_set():
            root.destroy()
        else:
            root.after(40, update)
    root.after(40, update)
    root.mainloop()
    worker.join()
    if errors:
        raise errors[0]
    print(json.dumps({key: value for key, value in manifest.items() if key != 'samples'}, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
