# FP8000 Optical Tracking — Engineering Handoff
Session: 2026-11-10

## System
Camera: FP8000, SN D20
Camera IP: 192.168.1.10
Laptop Ethernet: 192.168.1.1/24
RTDF: 1.5.31
OLS: 3.3-8
Camera runtime firmware: 2.47-0

## Trackers
BLUNT: 8110800, 3 fiducials
FEMUR: 8112210, 4 fiducials

Both trackers successfully registered and produced valid
6-DOF measurements in the recorded session.

## Dataset
pose_log_20261110_163531.txt

Contains timestamps, tracker IDs, quality, rotations,
translations, matrices, tip coordinates, and fiducial counts.

A simultaneous valid pair was found at timestamp 750126.852680.
Both trackers had quality 1.0 and complete fiducial detection.

Sustained tracking quality and dataset completeness
have not yet been fully evaluated.

## Registration and Geometry
Registration/femur_bone_registration_data.json
Registration/femur.ply
Tracker geometry files in autoload_tools/

## Remaining Engineering Work
1. Quantify simultaneous valid tracking coverage.
2. Parse and validate the full recorded dataset.
3. Confirm transform directions and matrix conventions.
4. Validate anatomical registration and probe-tip geometry.
5. Implement and test the probe-tip-to-femur transform chain.
6. Verify results using independent geometric checks.

## Important Notes
PTP time synchronization was not enabled.
Hardware timestamps in inspected samples were zero.
Application timestamps match for identified pose pairs.

No clinical accuracy or navigation validation established.
Verify usage authorization and data handling requirements.

## Integrity
SHA256_manifest.csv contains file checksums.
