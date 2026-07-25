# Steel Ball Recognition and Adhesion

This repository contains only the TI chassis integration and K230 vision assets
for the single steel-ball recognition and magnetic-adhesion task.

## Layout

- `ti/electric_competition_empty/`: CCS project. Import this directory into CCS.
- `k230/`: deploy `yolo.py`, `steelball_protocol.py`, and
  `steelball_yolov8n_320_topk_uint8.kmodel` to the K230 application path.
- `docs/`: TI handover, TI-K230 protocol, and vision design documents.

Unrelated turret vision sources are intentionally not part of this repository.
