# Fanuc M-6iB Domino Game

Industrial Robotics (University of Aveiro) — TP3, part 2. An interactive MATLAB domino game between a human player and a **Fanuc M-6iB** manipulator (TCP/IP via `RobCOMM` / `INITSERVER`). A USB camera detects the `60 × 30 × 30 mm` dominoes (pips `1`–`5`). The robot picks pieces from a bank whose pieces may rest **at different heights** (on black blocks) and docks them in a chain **on the table**, verifying each move with the camera.

---

## Work cell

```text
   image LEFT half (piece bank)           image RIGHT half (assembly board)
 ┌───────────────────────────────┐      ┌──────────────────────────────┐
 │ dominoes on the table (+0)    │      │  chain on the table,          │
 │ dominoes on black blocks      │ ───► │  in line along the robot Y    │
 │ (+60 mm, ...)                 │      │  axis                         │
 └───────────────────────────────┘      └──────────────────────────────┘
```

- **Bank**: dominoes (white top, black pips) lying on the matte black table or on **matte black blocks** of known height. Each piece has its own height `z_i` (requirement A): the robot lowers it by the support height when it places it on the table.
- **Board**: the table itself, right half of the image; the first piece (`[5|5]`) goes to `cfg.initialBoardPosMM` and the chain grows along robot Y.
- **How the height of a piece is found**: a domino closer to the camera looks bigger. For every blob the vision system tests each calibrated support level and keeps the one for which the piece measures `60 × 30 mm`. Near-ties resolve to the **higher** level (a too-high estimate only misses the grasp and is caught by the verification; a too-low one would drive the gripper into the piece).

---

## Project structure

```text
Fanuc M-6iB Domino Game (repository TP3)
├── domino_game.m                  # Entry point: set-up + turn loop
├── src/
│   ├── config/    create_config, load_calibrations, get_field_or_default
│   ├── camera/    camera_open, camera_snapshot, camera_close
│   ├── geometry/  build_planes, plane_at_height, px2mm, mm2px, homography helpers, angle helpers,
│   │              is_in_calibrated_area
│   ├── vision/    detect_dominoes (with height level), split_touching_blobs, detect_board_chain
│   ├── planning/  plan_robot_move, compute_gripper_angles
│   ├── robot/     robot_connect, execute_pick_and_place, move_*_safe, safe_retract, check_pick_place_reach, ...
│   ├── game/      GameState, perceive_scene, take_robot_turn, verify_move, print_scene, check_setup
│   └── ui/        update_visualization
├── calibration/
│   ├── capture_calibration_photos.m   # 1. checkerboard photos for the intrinsic calibration
│   ├── detect_table_corners.m         # 2. detects every checkerboard corner (+ P1..P4)
│   ├── pick_workspace_points.m        # 2b. extra table points covering the whole workspace
│   ├── compute_table_homography.m     # 3. fits the table homography, validates it, stores heights
│   ├── calibrate_bank_levels.m        # 4. support heights of the bank + apparent-size bias
│   ├── camera_calib.mat               # intrinsics (cameraParams)
│   └── table_homography.mat           # table-plane homography, Z heights, W/P/R, bank levels
├── tests/
│   ├── test_pipeline_offline.m        # offline: geometry, height levels, vision, planning, verification
│   ├── test_turn_flow_mock.m          # offline: full turn with a fake Fanuc (retry, error recovery)
│   ├── test_vision.m                  # live camera: same detection code as the game
│   ├── test_pixel_to_mm.m             # live camera: pixel -> mm, with/without height correction
│   ├── test_fanuc_comm.m              # live robot: RobCOMM, motion and gripper
│   ├── helpers/  mocks/               # synthetic scene painters, fake Fanuc functions
└── fanuctoolbox/                      # MATLAB TCP/IP minitoolbox for Fanuc RobCOMM (unchanged)
```

---

## Requirements

- **MATLAB** with Image Processing Toolbox, Computer Vision Toolbox and the *MATLAB Support Package for USB Webcams* (`webcam`); on Windows, Image Acquisition Toolbox (`winvideo`).
- **Fanuc M-6iB** running the KAREL **`INITSERVER` (`RobCOMM`)** on TCP port `4900` (default IP `192.168.0.230`; the LR Mate 200iD uses `192.168.0.231`).

---

## 1. Calibration guide (from scratch)

Keep the camera fixed from step 2 onwards: if it moves, repeat steps 2–4 (the intrinsics stay valid). The resolution must stay the one of the intrinsic calibration (`cameraParams.ImageSize`, currently `1280 × 960`); the game stops with a clear error otherwise.

| Step | Script | Needed when |
|---|---|---|
| 1 Intrinsics | `capture_calibration_photos.m` + Camera Calibrator | Only if the camera, lens focus or resolution changed |
| 2 Table corners | `detect_table_corners.m` | Always when (re)doing the homography |
| 2b Workspace points | `pick_workspace_points.m` | Recommended: covers both image halves |
| 3 Homography + heights | `compute_table_homography.m` | Always when (re)doing the homography |
| 4 Bank levels | `calibrate_bank_levels.m` | Whenever you use black blocks (requirement A) or change them |

### Step 1 — Intrinsics (`camera_calib.mat`)
Run `capture_calibration_photos.m`, take ~20 checkerboard photos at different positions and tilts, calibrate in `cameraCalibrator` with the real square size, export `cameraParams` and `save('calibration/camera_calib.mat', 'cameraParams')`.

### Step 2 — Table corners
Put the checkerboard **flat on the table, anywhere inside the camera view** (its position does not have to match any earlier calibration), and do not move it until step 3 is done. Run `detect_table_corners.m`: every inner corner is labelled `row,col` and the extremes are `P1..P4` (`P1=[1 1]`, `P2=[nRows 1]`, `P3=[1 nCols]`, `P4=[nRows nCols]`).

### Step 2b — Cover the whole workspace (recommended)
The projective map is only trustworthy where it is interpolated, and the checkerboard covers a small patch. Stick 6–8 tape crosses on the table, spread over **both halves** of the image (bank side and board side, especially the board start pose). Run `pick_workspace_points.m` and click them in order.

### Step 3 — Homography, heights and validation
With the robot in `T1`/`WORLD`, vertical closed gripper:
1. Touch the tip on `P1..P4` and write their `X Y` in `fitPoints` of `compute_table_homography.m` (the script refuses to run while they are `NaN`).
2. Touch 3–4 other checkerboard corners (middle ones) and write `[row col X Y]` in `validationPoints`: they are **not** used in the fit.
3. Touch each tape cross, in the same order you clicked them, and write the `X Y` in `extraPointsRobot`.
4. Touch the top of a domino lying on the table: `Z_domino_top`; read `W_vertical`, `P_vertical`, `R_base` (keep the old values if the tool did not change).
5. Run the script. With exactly 4 fit points the residual is 0 by construction: the **validation RMS** is the real accuracy (aim for < 2–3 mm). It also prints the calibrated area: the bank and the board start pose must lie inside it.

### Step 4 — Bank levels (requirement A)
1. Build black supports (matte black, flat top larger than the domino footprint, stable). The highest must be **≥ 50 mm**; keep a separation of ≥ 40–50 mm between supports.
2. Lay a domino on each support (and on the bare table), touch its top with the closed gripper and write the robot Z in `supportTouchZ` of `calibrate_bank_levels.m` (table first = `Z_domino_top`).
3. Run the script. At each prompt lay 1–3 dominoes on that support, spread over the left half. It measures the apparent-size bias of your camera/lighting, checks that every level is recognised and saves `bankLevelsMM` and `bankSizeBias`.

> The game derives the maps for every support level from the single table homography plus the camera intrinsics (`plane_at_height`). Setting `cfg.useHeightCorrection = false` restores the legacy "everything on the table plane" behaviour (and a single level).

---

## 2. Testing guide

### Offline (no robot, no camera)
```matlab
run('tests/test_pipeline_offline.m')   % geometry, height levels, bias calibration, planning, verification
run('tests/test_turn_flow_mock.m')     % complete turn with a fake Fanuc: success, failed grasp retry, error recovery
```
Both render synthetic scenes with the real calibration and must end with `ALL CHECKS PASSED`.

### With hardware
- `tests/test_vision.m` — live detection (bank with levels, board) using the same code as the game.
- `tests/test_pixel_to_mm.m` — compare the printed X/Y with a position touched by the gripper (do it for a piece on a block too).
- `tests/test_fanuc_comm.m` — low speed override (`15–20 %`), `STEP` off, `INITSERVER` running; reads pose, lifts `+20 mm`, opens/closes the gripper.

### Game in simulation mode
Set `cfg.simulationMode = true` in `src/config/create_config.m`, run `domino_game` and check the bank table (`Level` column), the chosen piece and the green target in the figure.

---

## 3. Running the live game

1. Bank on the left (some pieces on the black blocks), board area empty on the right; park the arm outside the camera view with the hoses untwisted.
2. `cfg.simulationMode = false`, `INITSERVER` running, safe speed override (`15–30 %`). With several levels, a live run is refused until `calibrate_bank_levels.m` has been run.
3. From the repository root run `domino_game`. Each turn: make your move (leave ~4 mm between pieces), clear your hand, press **`[ENTER]`**; `q` quits.

Each robot turn is closed-loop: plan → Pick & Place → new frame → **verify** (piece gone from the bank? piece at the target within `cfg.verify` tolerances?). A failed grasp is retried (`cfg.maxAttempts`); a robot error triggers a safe retract.

Missing conditions (the turn is passed with an explicit message): `no-bank`, `no-match`, `no-space`, `no-reach`; ambiguous heights, resolution mismatch, no level ≥ 50 mm and workspace outside the calibrated area are reported too. Three passes in a row flag a blocked game.

### Key parameters (`src/config/create_config.m`)
| Parameter | Meaning |
|---|---|
| `simulationMode` | Vision + planning without moving the robot |
| `robotIP`, `robotPort` | Controller address (`192.168.0.230:4900`) |
| `gripperRobotId` | `Gripper_Open/Close` scheme (1 = RO[1]/RO[2] pulses, 2 = DO[7]) — confirm for the M-6iB jaws |
| `bank.levelsMM`, `bank.sizeBias` | Support heights and apparent-size bias (from `calibrate_bank_levels.m`) |
| `zPick`, `zPlace`, `zSafe` | Gripping height on the table (a piece at level L is gripped at `zPick + L`), release height, travel height |
| `initialPiece`, `initialBoardPosMM`, `boardAxisAngleDeg` | Start piece and pose of the chain |
| `useHeightCorrection` | Height-aware pixel→mm maps (needed for several levels) |
| `verify.*`, `maxAttempts` | Closed-loop tolerances and pick retries |
| `gripperAngleOffsetDeg` | Set `90` if the jaws close along the 60 mm length |

---

## 4. Not verified yet (needs the lab)

The offline tests exercise the software with synthetic images and a fake robot. Still to confirm on the real cell: the support heights and size bias, the gripper scheme for the M-6iB (`gripperRobotId`), reach at the raised pick heights and `zSafe`, lighting/threshold behaviour with the black blocks, the accuracy of the height-corrected maps against touched positions, and the validation RMS of the table homography.
