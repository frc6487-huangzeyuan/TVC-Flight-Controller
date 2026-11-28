import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median


def load_rows(paths):
    for path in paths:
        with path.open(encoding="utf-8-sig") as source:
            for line_no, line in enumerate(source, 1):
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                    if not isinstance(row, dict):
                        raise ValueError("expected a JSON object")
                    yield row
                except ValueError as error:
                    raise ValueError(f"{path}:{line_no}: {error}") from error


def trustable(value):
    return type(value) in (float, int) and math.isfinite(value)


def config_key(row):
    boot, revision = row.get("boot"), row.get("config_rev")
    return (boot, revision) if type(boot) is int and type(revision) is int else None


def config_snapshots(rows):
    return {
        config_key(row): row for row in rows
        if row.get("type") == "config" and config_key(row) is not None
    }


def legacy_report(rows, center_deg, center_us):
    frames = Counter()
    slopes = [[], []]
    for row in rows:
        packet = row.get("packet", row)
        outputs = packet.get("outputs", {})
        if packet.get("firmware") != "tvc-gimbal-2.5.12":
            continue
        if not outputs.get("servo_enabled") or outputs.get("esc_armed") is not False:
            continue
        degrees = outputs.get("servo_deg", [])
        pwm = outputs.get("servo_pwm_us", [])
        if len(degrees) < 1 or len(pwm) < 1 or not all(map(trustable, (degrees[0], pwm[0]))):
            continue
        azimuth, pulse = degrees[0], pwm[0]
        frames[(round(azimuth, 2), pulse)] += 1
        delta = azimuth - center_deg
        if abs(delta) > 0.5:
            slopes[delta > 0].append(abs((pulse - center_us) / delta))
    return {
        "accepted_frames": frames.total(),
        "center_deg": center_deg,
        "center_us": center_us,
        "negative_us_per_logical_deg": median(slopes[0]) if slopes[0] else None,
        "positive_us_per_logical_deg": median(slopes[1]) if slopes[1] else None,
        "common_points": [
            {"logical_deg": degree, "pwm_us": pwm, "frames": count}
            for (degree, pwm), count in frames.most_common(10)
        ],
    }


def angles_from_pwm(config, pulses):
    if not config or not isinstance(config.get("maps"), list) or len(config["maps"]) != 2:
        return None
    angles = []
    for axis, (points, pulse) in enumerate(zip(config["maps"], pulses)):
        if not isinstance(points,list) or len(points) != 6 or not all(map(trustable,points)):
            return None
        lo, zero, hi, p0, p1, p2 = points
        maximum = 180 if axis == 0 else 60
        if not (-maximum <= lo <= -0.5 and zero == 0 and 0.5 <= hi <= maximum):
            return None
        if (axis == 0 and hi-lo > 182) or not all(500 <= p <= 2500 for p in (p0,p1,p2)):
            return None
        if not (p0+2 <= p1 and p1+2 <= p2 or p0-2 >= p1 and p1-2 >= p2) or pulse <= 0:
            return None
        index = 0 if (pulse <= p1) == (p0 < p2) else 1
        fraction = max(0,min(1,(pulse-points[3+index])/(points[4+index]-points[3+index])))
        angles.append(points[index]+fraction*(points[index+1]-points[index]))
    return angles


def observation_report(rows):
    rows = list(rows)
    configs = config_snapshots(rows)
    result = []
    for row in rows:
        if row.get("type") != "gimbal_observation":
            continue
        command = row.get("command_deg", [])
        measured = row.get("measured_deg", [])
        pwm = row.get("pwm_written_us", [])
        if not (len(command) == len(measured) == len(pwm) == 2):
            raise ValueError("gimbal observation must have two angles and two PWM values")
        if not all(map(trustable, [*command, *measured, *pwm])):
            raise ValueError("gimbal observation contains an invalid number")
        equivalent = angles_from_pwm(configs.get(config_key(row)),pwm)
        result.append({
            "firmware": row.get("fw"),
            "boot": row.get("boot"),
            "config_rev": row.get("config_rev"),
            "config_recorded": config_key(row) in configs,
            "ms": row.get("ms"),
            "mode": row.get("mode"),
            "command_deg": command,
            "measured_deg": measured,
            "pwm_written_us": pwm,
            "pwm_equivalent_deg": equivalent,
            "error_to_pwm_deg": [round(a-b,4) for a,b in zip(measured,equivalent)] if equivalent else None,
            "error_deg": [round(actual - target, 4) for target, actual in zip(command, measured)],
        })
    return {"observations": result, "accepted_observations": len(result), "config_snapshots": list(configs.values())}


def main():
    parser = argparse.ArgumentParser(description="Read actual TVC recordings without connecting to a device.")
    parser.add_argument("mode", choices=("legacy", "observations"))
    parser.add_argument("recording", type=Path, nargs="+")
    parser.add_argument("--center-deg", type=float)
    parser.add_argument("--center-us", type=float)
    args = parser.parse_args()
    if args.mode == "legacy" and (not trustable(args.center_deg) or not trustable(args.center_us)):
        parser.error("legacy recordings require --center-deg and --center-us from the recording")
    try:
        rows = load_rows(args.recording)
        report = legacy_report(rows, args.center_deg, args.center_us) if args.mode == "legacy" else observation_report(rows)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    found = report.get("accepted_frames", report.get("accepted_observations", 0))
    return 0 if found else 2


if __name__ == "__main__":
    raise SystemExit(main())
