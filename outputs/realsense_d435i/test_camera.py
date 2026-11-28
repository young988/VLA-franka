"""Camera-only D435i smoke test in the lerobot environment."""
import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

from lerobot.cameras.realsense import RealSenseCamera, RealSenseCameraConfig


SERIAL = "044322073013"
OUT = Path(__file__).parent / datetime.now().strftime("%Y%m%d_%H%M%S")
OUT.mkdir(parents=True, exist_ok=True)
REPORT = {"serial": SERIAL, "started": datetime.now().isoformat(), "sdk_modes": []}


def emit(label, value):
    print(label, json.dumps(value, ensure_ascii=False), flush=True)
    (OUT / "report.json").write_text(json.dumps(REPORT, indent=2, ensure_ascii=False))


def rate(timestamps, scale=1.0):
    unique = sorted(set(timestamps))
    return (len(unique) - 1) / ((unique[-1] - unique[0]) * scale) if len(unique) > 1 else 0


ctx = rs.context()
device = next(d for d in ctx.query_devices() if d.get_info(rs.camera_info.serial_number) == SERIAL)
REPORT["device"] = {
    key: device.get_info(value)
    for key, value in {
        "name": rs.camera_info.name,
        "firmware": rs.camera_info.firmware_version,
        "usb": rs.camera_info.usb_type_descriptor,
    }.items()
}
emit("DEVICE", REPORT["device"])

for requested_fps in (30, 15):
    result = {"requested_fps": requested_fps, "width": 640, "height": 480}
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(SERIAL)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, requested_fps)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, requested_fps)
    started = False
    try:
        profile = pipeline.start(config)
        started = True
        result["active_profiles"] = [str(p) for p in profile.get_streams()]
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        result["depth_scale_m"] = scale
        warmup_end = time.monotonic() + 2
        while time.monotonic() < warmup_end:
            pipeline.wait_for_frames(3000)
        host_times, color_times, depth_times, color_numbers, depth_numbers = [], [], [], [], []
        end = time.monotonic() + 5
        while time.monotonic() < end:
            frames = pipeline.wait_for_frames(3000)
            color, depth = frames.get_color_frame(), frames.get_depth_frame()
            if not color or not depth:
                raise RuntimeError("RGB or depth missing from frameset")
            host_times.append(time.perf_counter())
            color_times.append(color.get_timestamp())
            depth_times.append(depth.get_timestamp())
            color_numbers.append(color.get_frame_number())
            depth_numbers.append(depth.get_frame_number())
        rgb = np.asanyarray(color.get_data()).copy()
        depth_raw = np.asanyarray(depth.get_data()).copy()
        valid = depth_raw > 0
        result.update(
            status="pass",
            framesets=len(host_times),
            host_fps=rate(host_times),
            color_fps=rate(color_times, 0.001),
            depth_fps=rate(depth_times, 0.001),
            color_unique_frames=len(set(color_numbers)),
            depth_unique_frames=len(set(depth_numbers)),
            color_frame_number_gaps=int(sum(max(0, b-a-1) for a,b in zip(color_numbers, color_numbers[1:]))),
            depth_frame_number_gaps=int(sum(max(0, b-a-1) for a,b in zip(depth_numbers, depth_numbers[1:]))),
            rgb_shape=list(rgb.shape),
            rgb_dtype=str(rgb.dtype),
            rgb_mean=float(rgb.mean()),
            rgb_std=float(rgb.std()),
            depth_shape=list(depth_raw.shape),
            depth_dtype=str(depth_raw.dtype),
            valid_depth_fraction=float(valid.mean()),
            depth_m_percentiles=dict(zip(["p05", "p50", "p95"], (np.percentile(depth_raw[valid], [5,50,95])*scale).tolist())) if valid.any() else {},
        )
        assert rgb.shape == (480,640,3) and rgb.dtype == np.uint8
        assert depth_raw.shape == (480,640) and depth_raw.dtype == np.uint16
        assert valid.any(), "No nonzero depth pixels"
        prefix = OUT / f"sdk_{requested_fps}fps"
        assert cv2.imwrite(str(prefix)+"_rgb.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        assert cv2.imwrite(str(prefix)+"_depth_raw.png", depth_raw)
        depth_display = cv2.applyColorMap((np.clip(depth_raw.astype(float)*scale/3.0,0,1)*255).astype(np.uint8), cv2.COLORMAP_TURBO)
        depth_display[~valid] = 0
        preview = np.concatenate([cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),depth_display],axis=1)
        cv2.putText(preview,"RGB",(12,28),cv2.FONT_HERSHEY_SIMPLEX,0.8,(255,255,255),2)
        cv2.putText(preview,"Depth: 0-3 m (black = invalid)",(652,28),cv2.FONT_HERSHEY_SIMPLEX,0.65,(255,255,255),2)
        assert cv2.imwrite(str(prefix)+"_preview.jpg",preview)
    except Exception as exc:
        result.update(status="fail", error=f"{type(exc).__name__}: {exc}")
    finally:
        if started:
            pipeline.stop()
    REPORT["sdk_modes"].append(result)
    emit("SDK_MODE", result)
    time.sleep(0.5)

passing = [r for r in REPORT["sdk_modes"] if r["status"] == "pass"]
if passing:
    best = max(passing,key=lambda r: min(r["host_fps"],r["color_fps"],r["depth_fps"]))
    cfg = RealSenseCameraConfig(serial_number_or_name=SERIAL, width=640, height=480, fps=best["requested_fps"], use_rgb=True, use_depth=True, warmup_s=2)
    camera = RealSenseCamera(cfg)
    result = {"fps": cfg.fps}
    try:
        camera.connect()
        timestamps = []
        ages = []
        end = time.monotonic() + 5
        while time.monotonic() < end:
            camera.async_read(timeout_ms=2000)
            with camera.frame_lock:
                rgb = camera.latest_color_frame.copy()
                depth = camera.latest_depth_frame.copy()
                stamp = camera.latest_timestamp
            assert rgb.shape == (480,640,3) and rgb.dtype == np.uint8
            assert depth.shape == (480,640,1) and depth.dtype == np.uint16
            timestamps.append(stamp)
            ages.append((time.perf_counter()-stamp)*1000)
        assert len(set(timestamps)) > 1, "Frames did not advance"
        result.update(status="pass", samples=len(timestamps), unique_timestamps=len(set(timestamps)), host_fps=rate(timestamps), max_frame_age_ms=max(ages), rgb_shape=list(rgb.shape), depth_shape=list(depth.shape))
        assert cv2.imwrite(str(OUT/"lerobot_rgb.png"), cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
        assert cv2.imwrite(str(OUT/"lerobot_depth_raw.png"),depth[:,:,0])
        REPORT["recommended_camera_config"] = {"type":"intelrealsense","serial_number_or_name":SERIAL,"width":640,"height":480,"fps":cfg.fps,"use_rgb":True,"use_depth":True}
    except Exception as exc:
        result.update(status="fail",error=f"{type(exc).__name__}: {exc}")
    finally:
        if camera.is_connected:
            camera.disconnect()
    REPORT["lerobot"] = result
    emit("LEROBOT",result)

pipeline = rs.pipeline()
config = rs.config()
config.enable_device(SERIAL)
config.enable_stream(rs.stream.accel,rs.format.motion_xyz32f,63)
config.enable_stream(rs.stream.gyro,rs.format.motion_xyz32f,200)
samples = {"accel":[],"gyro":[]}


def on_motion(frame):
    if frame.is_motion_frame():
        kind = "accel" if frame.get_profile().stream_type()==rs.stream.accel else "gyro"
        vec = frame.as_motion_frame().get_motion_data()
        samples[kind].append([frame.get_timestamp(),vec.x,vec.y,vec.z])


started = False
try:
    pipeline.start(config,on_motion)
    started = True
    time.sleep(3)
    pipeline.stop()
    started = False
    result = {"status":"pass"}
    for kind, values in samples.items():
        data = np.asarray(values)
        assert len(values)>10 and np.isfinite(data).all(), f"Invalid {kind} samples"
        result[kind] = {"samples":len(values),"fps":rate(data[:,0].tolist(),0.001),"mean_xyz":data[:,1:].mean(axis=0).tolist(),"unit":"m/s^2" if kind=="accel" else "rad/s"}
except Exception as exc:
    result = {"status":"fail","error":f"{type(exc).__name__}: {exc}"}
finally:
    if started:
        pipeline.stop()
REPORT["imu"] = result
emit("IMU",result)
REPORT["finished"] = datetime.now().isoformat()
REPORT["output_directory"] = str(OUT)
emit("OUTPUT", str(OUT))
