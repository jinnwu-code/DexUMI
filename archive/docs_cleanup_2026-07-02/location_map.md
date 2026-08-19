# Documentation Location Map

Use this map to decide where new notes should go.

## Root

- `README.md`: short project overview and the single most important current command.
- `environment.yml`: Conda environment.
- `requirements.txt`: pip dependency list.

## `docs\`

Project-level planning and reference documents:

- `bringup_checklist.md`: current hardware checklist.
- `firmware_summary.md`: firmware history, HEX files, ADS1256 notes, calibration commands.
- `project_roadmap.md`: current forward plan.
- `setup_environment.md`: dependency and tool setup.
- `command_cheatsheets.md`: index of runnable command sheets.
- `location_map.md`: this file.

## `joint_encoder\`

Everything related to encoders, ADS1256, Nucleo/STM32, Arduino legacy tests, calibration, and logs.

- `joint_encoder\scripts\COMMANDS.md`: runnable encoder commands.
- `joint_encoder\stm32\nucleo_f042k6_dexumi_socket_lookup.md`: wiring lookup table.
- `joint_encoder\calibration\`: current calibration JSON and calibration source logs.
- `joint_encoder\logs\`: raw or processed encoder logs.

## `wrist_camera\`

Everything related to the RealSense D405 wrist-camera replacement.

- `wrist_camera\notes.md`: design notes and original phone-vs-D405 reasoning.
- `wrist_camera\scripts\COMMANDS.md`: runnable camera commands.
- `wrist_camera\captures\`: camera test captures.
- `wrist_camera\calibration\`: camera calibration files.

## `dataset_packaging\`

Dataset research and future export tooling.

- `dataset_packaging\lerobot_dataset_research.md`: LeRobot format notes.
- `dataset_packaging\export_scripts\COMMANDS.md`: planned exporter commands.
- `dataset_packaging\raw_sessions\`: future synchronized raw sessions.

## `external\`

Upstream reference code. Do not mix active bring-up notes into this folder.

## `archive\`

Use this only for retired notes, superseded experiments, or files kept for traceability.
If a document is still useful for current work, merge it into the proper active folder instead of archiving it.
