# Committed SO-101 calibration snapshot

This repository includes the calibration material and raw images explicitly requested for publication on 29 November 2026.

- `../so101-5B7B015191-calibration-20261129-125120/`: native servo setup and calibration for arm serial `5B7B015191`.
- `local/so101-wrist/intrinsics/`: 25 raw images with annotations and detection metadata.
- `local/so101-wrist/handeye/`: 25 raw images with annotations and measured robot poses.
- `local/so101-wrist/validation/`: 6 independent raw validation images with annotations and metadata.
- `local/so101-wrist/.robot_calibration.json`: accepted camera calibration, robot identity and validation results.
- `local/so101-wrist/intrinsics.json`, `handeye.json`, `validation.json`, `wrist-optics-fields.json`: calibration results and application optics fields.
- `boards/`, `../output/pdf/`, and `wrist-calibration.md`: board definitions, printable targets and calibration instructions.

Existing ignore rules still exclude new local sessions by default. These selected snapshot files are tracked explicitly. Runtime locks, credentials and Python caches are excluded. Calibration is specific to this arm, camera resolution and wrist mount; workspace landmarks still require a survey for physical trajectory monitoring.
