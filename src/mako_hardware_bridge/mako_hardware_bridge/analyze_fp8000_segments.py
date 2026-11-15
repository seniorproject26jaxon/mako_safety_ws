"""Find continuous synchronized FP8000 tracking segments."""

import sys

from mako_hardware_bridge.fp8000_log_parser import (
    PROBE_ID,
    FEMUR_ID,
    parse_pose_line,
)

MAX_GAP_SECONDS = 0.05


def main(log_path):
    timestamps = {}

    with open(log_path, encoding="utf-8", errors="replace") as log:
        next(log)

        for line in log:
            pose = parse_pose_line(line)

            if pose is None:
                continue

            timestamp = pose["timestamp"]
            timestamps.setdefault(timestamp, set()).add(pose["tool_id"])

    paired = sorted(
        timestamp
        for timestamp, tools in timestamps.items()
        if PROBE_ID in tools and FEMUR_ID in tools
    )

    segments = []
    current = []

    for timestamp in paired:
        if current and timestamp - current[-1] > MAX_GAP_SECONDS:
            segments.append(current)
            current = []

        current.append(timestamp)

    if current:
        segments.append(current)

    segments.sort(key=len, reverse=True)

    if segments:
        longest = segments[0]

        gaps_ms = [
            (b - a) * 1000
            for a, b in zip(longest, longest[1:])
        ]

        print(f"Longest segment maximum gap: {max(gaps_ms):.3f} ms")
        print(
            "Longest segment gaps over 20 ms:",
            sum(gap > 20 for gap in gaps_ms)
        )
        print()

    print(f"Synchronized timestamps: {len(paired)}")
    print(f"Segments: {len(segments)}")
    print()

    for index, segment in enumerate(segments[:5], start=1):
        duration = segment[-1] - segment[0]

        print(
            f"Segment {index}: "
            f"{len(segment)} paired samples, "
            f"{duration:.3f} seconds, "
            f"start={segment[0]:.6f}, "
            f"end={segment[-1]:.6f}"
        )


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit(
            "Usage: python3 analyze_fp8000_segments.py LOG_PATH"
        )

    main(sys.argv[1])