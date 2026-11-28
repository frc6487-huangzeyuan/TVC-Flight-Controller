"""Summarize recorded target tracking without connecting to a flight controller."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from angle_report import config_key, config_snapshots, load_rows, trustable


def pair(value):
    return isinstance(value, list) and len(value) == 2 and all(map(trustable, value))


def inventory(rows):
    counts = Counter()
    above_stop = Counter()
    for row in rows:
        packet = row.get("packet")
        if isinstance(packet, dict):
            firmware = packet.get("firmware")
            control = packet.get("control")
            outputs = packet.get("outputs")
            if not isinstance(firmware, str) or not isinstance(control, dict) or not isinstance(outputs, dict):
                continue
            if control.get("auto_enabled") is not True:
                mode = "manual_or_idle"
            elif outputs.get("esc_armed") is False:
                mode = "automatic_esc_unarmed"
            elif outputs.get("esc_armed") is True:
                mode = "automatic_esc_armed"
            else:
                mode = "automatic_esc_unknown"
            counts[firmware, mode] += 1
            pulse, stop = outputs.get("esc_us"), outputs.get("esc_stop_us")
            if (mode == "automatic_esc_armed" and outputs.get("esc_signal_enabled") is True
                    and trustable(pulse) and trustable(stop) and pulse > stop):
                above_stop[firmware, mode] += 1
        elif row.get("type") == "state" and str(row.get("fw", "")).startswith("tvc-bench-control-"):
            counts[row["fw"], row.get("mode", "unknown")] += 1
    result = []
    for (firmware,mode), count in sorted(counts.items()):
        entry = {"firmware": firmware, "mode": mode, "frames": count}
        if mode == "automatic_esc_armed":
            entry["pwm_above_stop_frames"] = above_stop[firmware,mode]
        result.append(entry)
    return result


def tracking_segments(rows, max_gap_ms):
    segment = []
    for row in rows:
        if row.get("type") != "state":
            continue
        valid = (
            str(row.get("fw", "")).startswith("tvc-bench-control-")
            and row.get("mode") == "auto" and row.get("fault") == "none" and row.get("ready") is True
            and trustable(row.get("ms")) and pair(row.get("goal_deg"))
            and pair(row.get("angle_deg")) and pair(row.get("active_goal_deg"))
        )
        last = segment[-1] if segment else None
        if last and (not valid or not (
            0 < row["ms"] - last["ms"] <= max_gap_ms
            and row["fw"] == last["fw"] and row["goal_deg"] == last["goal_deg"]
            and row.get("imu") == last.get("imu")
            and config_key(row) == config_key(last)
        )):
            yield segment
            segment = []
        if valid:
            segment.append(row)
    if segment:
        yield segment


def segment_metrics(segment, tolerance_deg, hold_ms):
    goal = segment[0]["goal_deg"]
    squared_error = 0
    peak = 0
    longest = 0
    hold_start = None
    first_hold_ms = None
    for row in segment:
        error = math.dist(row["angle_deg"], goal)
        squared_error += error * error
        peak = max(peak, error)
        reference_ready = math.dist(row["active_goal_deg"], goal) <= 0.05
        if error > tolerance_deg or not reference_ready:
            hold_start = None
            continue
        if hold_start is None:
            hold_start = row["ms"]
        duration = row["ms"] - hold_start
        longest = max(longest, duration)
        if first_hold_ms is None and duration >= hold_ms:
            first_hold_ms = hold_start
    return {
        "firmware": segment[0]["fw"],
        "boot": segment[0].get("boot"),
        "config_rev": segment[0].get("config_rev"),
        "goal_deg": goal,
        "frames": len(segment),
        "start_ms": segment[0]["ms"],
        "end_ms": segment[-1]["ms"],
        "rms_error_deg": round(math.sqrt(squared_error / len(segment)), 4),
        "peak_error_deg": round(peak, 4),
        "longest_in_band_ms": longest,
        "first_hold_started_ms": first_hold_ms,
        "ended_in_band": hold_start is not None,
    }


def independent_observations(rows, configs):
    result = []
    for row in rows:
        if row.get("type") != "attitude_observation":
            continue
        goal = row.get("goal_deg")
        estimated = row.get("estimated_deg")
        measured = row.get("measured_deg")
        if not all(map(pair,(goal,estimated,measured))) or not trustable(row.get("ms")):
            raise ValueError("independent attitude observation has invalid angles or time")
        result.append({
            "firmware": row.get("fw"),
            "boot": row.get("boot"),
            "config_rev": row.get("config_rev"),
            "config_recorded": config_key(row) in configs,
            "mode": row.get("mode"),
            "ms": row["ms"],
            "goal_deg": goal,
            "estimated_deg": estimated,
            "measured_deg": measured,
            "error_to_goal_deg": round(math.dist(measured,goal), 4),
            "error_to_imu_deg": round(math.dist(measured,estimated), 4),
        })
    return result


def preview_outputs(rows):
    groups = {}
    for row in rows:
        packet = row.get("packet")
        if isinstance(packet, dict):
            control = packet.get("control") or {}
            outputs = packet.get("outputs") or {}
            if (control.get("auto_enabled") is not True or outputs.get("esc_armed") is not False
                    or outputs.get("servo_enabled") is not True):
                continue
            firmware = packet.get("firmware")
            mode = "legacy_automatic_esc_unarmed"
            commands = outputs.get("servo_deg")
            pwm = outputs.get("servo_pwm_us")
            travel = (control.get("servo_travel") or {}).get("effective_us")
            center_deg = 135
            elevation_travel = travel[1] if isinstance(travel,list) and len(travel) == 2 else None
            center_us = elevation_travel[1] if isinstance(elevation_travel,list) and len(elevation_travel) == 3 else None
        elif row.get("type") == "state" and row.get("mode") == "preview" and row.get("gimbal_enabled") is True:
            firmware = row.get("fw")
            mode = "preview"
            commands = row.get("gimbal_cmd_deg")
            channels = row.get("pwm_written_us")
            pwm = channels[:2] if isinstance(channels,list) else None
            center_deg = 0
            center_us = None
        else:
            continue
        if not isinstance(firmware,str) or not pair(commands) or not pair(pwm):
            continue
        group = groups.setdefault((firmware,mode),[])
        group.append((commands,pwm,center_deg,center_us))
    results = []
    for (firmware,mode), group in sorted(groups.items()):
        az = [pwm[0] for _,pwm,_,_ in group]
        el = [pwm[1] for _,pwm,_,_ in group]
        centers = sorted({center for *_,center in group if trustable(center)})
        results.append({
            "firmware": firmware, "mode": mode, "frames": len(group),
            "azimuth_pwm_range_us": [min(az),max(az)],
            "elevation_pwm_range_us": [min(el),max(el)],
            "elevation_center_pwm_us": centers,
            "elevation_command_frames_near_center": sum(abs(cmd[1]-center) <= 0.5 for cmd,_,center,_ in group),
            "near_center_tolerance_deg": 0.5,
        })
    return results


def slider_summary(rows):
    positions = {"measured": [], "command": []}
    for row in rows:
        source = row.get("cg_source")
        if row.get("type") == "state" and row.get("cg_valid") is True and source in positions:
            if trustable(row.get("cg_mm")):
                positions[source].append(row["cg_mm"])
    return {
        source: {"frames": len(values), "range_mm": [min(values),max(values)] if values else None}
        for source, values in positions.items()
    }


def report(paths, tolerance_deg, hold_ms, max_gap_ms):
    recordings = []
    for path in paths:
        rows = list(load_rows([path]))
        configs = config_snapshots(rows)
        segments = [
            segment_metrics(segment, tolerance_deg, hold_ms)
            for segment in tracking_segments(rows, max_gap_ms)
        ]
        for segment in segments:
            segment["config_recorded"] = config_key(segment) in configs
        recordings.append({
            "recording": path.parent.name + "/" + path.name,
            "inventory": inventory(rows),
            "target_segments": segments,
            "config_snapshots": list(configs.values()),
            "independent_observations": independent_observations(rows, configs),
            "slider": slider_summary(rows),
            "preview_outputs": preview_outputs(rows),
        })
    return {
        "error_source": "onboard IMU estimate",
        "tolerance_deg": tolerance_deg,
        "required_hold_ms": hold_ms,
        "max_frame_gap_ms": max_gap_ms,
        "recordings": recordings,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, nargs="+")
    parser.add_argument("--tolerance-deg", type=float, required=True)
    parser.add_argument("--hold-ms", type=int, required=True)
    parser.add_argument("--max-gap-ms", type=int, default=250)
    args = parser.parse_args()
    if not trustable(args.tolerance_deg) or min(args.tolerance_deg,args.hold_ms,args.max_gap_ms) <= 0:
        parser.error("tolerance, hold interval and maximum sample gap must be positive")
    try:
        result = report(args.recording,args.tolerance_deg,args.hold_ms,args.max_gap_ms)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))


if __name__ == "__main__":
    main()
