# Vision architecture
```
camera -> YOLO detector -> stable selection -> ROI refinement -> 1-5 frame average -> curiosity.cube.v1 message
          (~5 FPS, coarse)                     (new fast frames)  -> 256x256 masks  -> mask burst for the grasp planner
```
No perception module imports serial or servo code (tested).

| Module (`so101_pickup/`) | Job |
|---|---|
| `perception_scheduler` | how often to run YOLO: idle 1, searching 4, confirmation 8, verification 5 FPS; at most 2 when hot |
| `table_calib` | pixels to millimetres and back, uncertainty, camera-moved check; refuses invalid or synthetic calibrations |
| `cube_geometry`, `temporal` | cube centre and yaw from corners; average of up to five frames |
| `perception_pipeline` | joins these: `measure` (one frame), `measure_burst` (up to five) |
| `cube_v1` | sender for `../VISION_INTERFACE.md` |
| `mask_v1` | rectified mask bursts for `../MASK_INTERFACE.md` |
| `mock_planner` | loopback stand-in for the arm side; only ever answers `unverified` or `rejected` |
| `localization_eval`, `error_structure`, `dataset` | measuring tools |
| `hardware_lock` | two-key lock in front of the servo port |

OpenCV parts live in `vision/` and run in a throwaway container without network or devices (`scripts/in_vision_container.sh`).

## Interface rules we apply
- Position is sent only if fresh within 100 ms **including clock uncertainty**, inside the workspace, and certain to 5 mm.
- A burst is dated by its **oldest** frame. Bursts that moved more than 2 mm, or lack a usable newest frame, are dropped.
- Yaw is sent only from refined corners, never from a YOLO box. A failed refinement never falls back to the box.
- Masks: newest first, 1 mm cells, X = 107 + column, Y = row - 128 (mm), one object, not cropped. `burst.frames` is what
  `MaskSession.propose()` takes. Both formats were tried offline
  against the published planner code on rendered cubes; see [INTEGRATION.md](INTEGRATION.md).
- Mask height: the document's camera uses a plane 12 mm above the table. Our cube masks show the top face, so they are
  rectified at 24 mm. For other objects pass their outline's height; a wrong height shifts the mask.
- Masks come from colour separation (`roi_refine.instance_mask`), not a network. It needs a plain contrasting table and one
  object per box, and has been tested on rendered cubes only, not on irregular trash.

## Not connected yet
1. **Live burst capture into refinement.** picamera2 is on the host, OpenCV only in the container. Either install OpenCV on
   the host or pass frames to the container. The live detector still reports presence only.
2. **A transport and clock sync** to the real arm computer. Neither document defines one; the mock uses loopback HTTP.
3. **The shared frame and grasp log.** x and y agree; z, the gripper reference point, yaw and success rules do not. See [INTEGRATION.md](INTEGRATION.md).
