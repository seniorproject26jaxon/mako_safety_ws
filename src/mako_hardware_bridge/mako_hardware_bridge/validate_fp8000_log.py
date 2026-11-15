"""Validate recorded FP8000 rotation matrices."""

import sys
from collections import Counter

from mako_hardware_bridge.fp8000_log_parser import (
    PROBE_ID,
    parse_pose_line,
    validate_rotation,
    validate_probe_tip,
)

def main(log_path):
    counts = Counter()

    with open(log_path, encoding="utf-8", errors="replace") as log:
        next(log)

        for line in log:
            counts["total_log_rows"] += 1

            fields = line.split()
            quality = float(fields[5])

            if 0.0 < quality < 1.0:
                adjusted_fields = fields.copy()
                adjusted_fields[5] = "1"

                candidate = parse_pose_line(" ".join(adjusted_fields))

                if candidate is None:
                    counts["partial_quality_parse_failure"] += 1
                elif validate_rotation(candidate):
                    counts["partial_quality_valid_rotation"] += 1
                    if candidate["tool_id"] != PROBE_ID:
                        counts["partial_quality_femur_records"] += 1
                    if candidate["tool_id"] == PROBE_ID:
                        passed, error, _ = validate_probe_tip(candidate)

                        if passed:
                            counts["partial_quality_probe_tip_pass"] += 1
                        else:
                            counts["partial_quality_probe_tip_fail"] += 1
                else:
                    counts["partial_quality_invalid_rotation"] += 1

            if quality == 0:
                counts["quality_zero"] += 1
            elif quality < 0.5:
                counts["quality_below_0_5"] += 1
            elif quality < 0.9:
                counts["quality_0_5_to_0_9"] += 1
            elif quality < 1.0:
                counts["quality_0_9_to_1"] += 1
            else:
                counts["quality_1"] += 1

            pose = parse_pose_line(line)

            if pose is None:
                counts["excluded_rows"] += 1

                fields = line.split()

                if len(fields) < 28:
                    counts["too_few_fields"] += 1
                elif fields[3] not in ("8110800", "8112210"):
                    counts["other_tool_id"] += 1
                elif fields[5] != "1":
                    counts["non_valid_quality"] += 1
                else:
                    counts["other_parse_failure"] += 1

                continue

            counts["valid_quality_records"] += 1

            if validate_rotation(pose):
                counts["valid_rotations"] += 1
            else:
                counts["invalid_rotations"] += 1

    for key, value in counts.items():
        print(f"{key}: {value}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python3 validate_fp8000_log.py LOG_PATH")

    main(sys.argv[1])