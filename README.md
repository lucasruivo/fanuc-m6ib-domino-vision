# Fanuc M-6iB: Vision-Guided Domino Game

Interactive domino game between a human player and a **Fanuc M-6iB** industrial manipulator, developed for the **Industrial Robotics** course (MRSI, Department of Mechanical Engineering, **University of Aveiro**).

[![Watch Demo on YouTube](https://img.shields.io/badge/YouTube-Demo%20Video-red?logo=youtube&logoColor=white)](https://youtu.be/gPrcPrzrHnM)
[![Report EN](https://img.shields.io/badge/Report-English%20PDF-blue)](report/report_en.pdf)
[![Report PT](https://img.shields.io/badge/Relatório-Português%20PDF-green)](report/report_pt.pdf)
![MATLAB](https://img.shields.io/badge/MATLAB-Computer%20Vision-0076A8)
![Fanuc TP](https://img.shields.io/badge/Fanuc%20M--6iB-RobCOMM%20%26%20TP-FFCC00?logoColor=black)

---

## Demonstration Video

> **The YouTube video is the primary demonstration of the system running live on the real Fanuc M-6iB hardware.** *(Captions are in Portuguese.)*

<p align="center">
  <a href="https://youtu.be/gPrcPrzrHnM">
    <img src="report/images/manipulador_fanuc.jpg" alt="Fanuc M-6iB Domino Game - Watch Demonstration on YouTube" width="700">
  </a>
  <br>
  <a href="https://youtu.be/gPrcPrzrHnM"><strong>▶ Watch the full demonstration on YouTube</strong></a>
</p>

---

## Technical Reports

Both English and Portuguese versions of the assignment report are available in [`report/`](report/) (including LaTeX sources and figures):

| Language | PDF | LaTeX Source | Notes |
| --- | --- | --- | --- |
| **English** | [`report/report_en.pdf`](report/report_en.pdf) | [`report/report_en.tex`](report/report_en.tex) | Full English translation of the technical report |
| **Portuguese** | [`report/report_pt.pdf`](report/report_pt.pdf) | [`report/report_pt.tex`](report/report_pt.tex) | Original submitted report (Universidade de Aveiro) |

---

## System Overview

The assignment consists of two parts on the **Fanuc M-6iB** robot equipped with a two-finger pneumatic gripper:

- **Part 1 (`part1_tp/`):** Pre-programmed **Teach Pendant (TP)** routine ([`TP3_RI_119240_118849_TEST.LS`](part1_tp/TP3_RI_119240_118849_TEST.LS)) executing four pick-and-place cycles using joint (`J`), linear (`L`), and circular (`C`) motions without vision.
- **Part 2 (`domino_game.m`, `source/`):** **Vision-guided domino game** in MATLAB communicating with the robot over TCP/IP (`RobCOMM` / `INITSERVER`). The robot reads `60 × 30 × 30 mm` dominoes (pip values `1` to `5`) from a **bank** on the left half of the camera view, reconstructs the straight chain along the robot `Y` axis on the **board** (right half), selects a matching piece, rotates its wrist to compensate for the piece angle, and docks it onto an open end.

### Experimental Setup

<p align="center">
  <img src="report/images/esquema.jpg" alt="Setup schematic and camera field of view" width="650"><br>
  <sub><i>System schematic and overhead camera field of view (AI-generated diagram).</i></sub>
</p>

### Computer Vision & Move Planning

<table>
  <tr>
    <td align="center" width="50%">
      <img src="report/images/first.jpg" alt="Empty board with 5 bank pieces and TARGET [2|4]" width="100%"><br>
      <sub><i>Empty board: 5 bank pieces detected and initial placement <code>TARGET [2|4]</code>.</i></sub>
    </td>
    <td align="center" width="50%">
      <img src="report/images/last.jpg" alt="Four-piece chain with open ends [5, 1] and TARGET [4|5]" width="100%"><br>
      <sub><i>4-piece chain: open ends <code>[5, 1]</code> and next placement <code>TARGET [4|5]</code>.</i></sub>
    </td>
  </tr>
</table>

---

## How It Works (Part 2 Pipeline)

1. **Calibration & Homography (`calibration/`)**
   - Intrinsic camera calibration (`camera_calib.mat`) via MATLAB's *Camera Calibrator* app using checkerboard images.
   - Extrinsic plane-to-plane projective homography (`fitgeotform2d`) mapping image pixels to robot world millimeters across 4 outer checkerboard corners (`P1`–`P4`), saved alongside calibrated gripper heights (`Z_domino_top`, `Z_safe`, `Z_pick`) and vertical orientation (`W`, `P`, `R_base`) in `table_homography.mat`.
   - Camera exposure, brightness, and contrast were tuned with *CameraController* to produce high-contrast imagery where white domino faces and dark pips separate cleanly against the matte black table.

2. **Computer Vision (`source/vision/`)**
   - Undistorted frames are split vertically at `44%` of the image width (`bank | board`).
   - Segmentation runs `rgb2gray` → Otsu thresholding → morphological opening → hole filling → small-blob removal → `splitTouchingBlobs`.
   - Candidate blobs are validated against real-world `60 × 30 mm` dimensions (±`12 mm`) via the homography; pips are filtered by diameter (`4–11 mm`) and circularity (`≥ 0.55`), then counted on each side of the centroid along the major axis.
   - On the board side, `detectRightOpenEnds` links neighboring half-dominoes (`< 52 mm`) into a linear chain and extracts the two open ends.

3. **Move Planning & Docking (`source/logic/`)**
   - Empty board: plays the initial piece `[4|2]` at the fixed start pose `(710.0, 226.375) mm` aligned with the robot `Y` axis.
   - Non-empty board: filters bank pieces matching either open end and computes an inline docking position along `±Y`:
     `p_new = p_half + (w + g) · d̂ + (l / 4) · d̂` (`w = 30 mm`, `l = 60 mm`, `g = 12 mm`).
   - Candidates are accepted only if all 4 corners remain inside the board region, no overlap occurs, and `Check_Pos` confirms controller reachability.
   - Wrist orientation picks between `0°` and `180°` grip symmetry to minimize cumulative J6 twist (protecting the pneumatic hoses), inserting an intermediate `R_base` waypoint if rotation exceeds `170°`.

4. **Safe Execution (`source/robot/`)**
   - Executes an inverted-U portal trajectory: vertical lift to `Z_safe`, horizontal travel, vertical descent at approach speed, gripper actuation, and vertical lift back to `Z_safe`.
   - `moveCartAbsSafe` and `moveJointsSafe` poll `Get_Cart_Abs` / `Get_Joints` until physical arrival and settling are confirmed (`4 mm` travel tolerance, `1.5 mm` grab/release tolerance, `3°` orientation tolerance).
   - Unwinds J6 in mid-air and retracts the arm out of the camera field of view after every turn.
   - Handles invalid/missing conditions gracefully (empty bank, no matching piece, no space/reach, missing initial `[4|2]`, or board unexpectedly becoming empty mid-game).

---

## Part 1: Teach Pendant Program (`part1_tp/`)

The standalone TP program [`part1_tp/TP3_RI_119240_118849_TEST.LS`](part1_tp/TP3_RI_119240_118849_TEST.LS) moves a piece from `Y < 0` to `Y > 0` across **four pick-and-place cycles** without vision, using `UFRAME_NUM=1`, `UTOOL_NUM=1`, `50%` override, `FINE` terminations on pick/place points, and `CNT` blending on transit waypoints:

| Item | Count |
| --- | --- |
| Effective lines | 50 |
| Joint moves (`J`) | 17 |
| Linear moves (`L`) | 14 |
| Circular moves (`C`) | 3 |
| Gripper calls (`HANDOPEN` / `HANDCLOS`) | 9 (5 open, 4 close) |

---

## Project Structure

```text
fanuc-m6ib-domino-vision/
├── domino_game.m                        # Main game entry point (Part 2)
├── README.md                            # Project documentation
├── .gitignore
├── part1_tp/
│   └── TP3_RI_119240_118849_TEST.LS     # Part 1 Fanuc Teach Pendant program
├── report/
│   ├── report_en.pdf                    # Technical report (English PDF)
│   ├── report_en.tex                    # Technical report (English LaTeX source)
│   ├── report_pt.pdf                    # Technical report (Portuguese PDF)
│   ├── report_pt.tex                    # Technical report (Portuguese LaTeX source)
│   └── images/                          # Shared figures (setup, robot, vision HUD)
├── source/
│   ├── config/
│   │   ├── loadCalibrations.m           # Loads camera_calib.mat & table_homography.mat
│   │   └── createConfig.m               # Central configuration (IP, Z heights, thresholds)
│   ├── vision/
│   │   ├── captureCalibratedImage.m     # USB webcam capture + lens undistortion
│   │   ├── detectDominoesInRegion.m     # Domino & pip detection (+ touching-blob split)
│   │   ├── detectLeftPieces.m           # Available pieces table (left half)
│   │   ├── detectRightOpenEnds.m        # Chain reconstruction & open ends (right half)
│   │   ├── pixelToTable.m               # Homography projection (pixels -> robot mm)
│   │   └── updateVisualization.m        # Live MATLAB vision & planning HUD
│   ├── logic/
│   │   ├── selectAndPlanMove.m          # Move selection, Y docking & J6 twist minimization
│   │   └── wrapAngle180.m               # Angle wrapping to [-180, 180) deg
│   └── robot/
│       ├── configureRetractPose.m       # High-Z out-of-FOV retract pose & neutral J6
│       ├── executePickAndPlaceFanuc.m   # Inverted-U Pick & Place + J6 unwind + retract
│       ├── moveCartAbsSafe.m            # TCP-flushed Mov_Cart_Abs + arrival verification
│       ├── moveJointsSafe.m             # TCP-flushed Mov_Joints + arrival verification
│       ├── liftVerticallyIfLow.m        # Vertical lift to Z_safe before horizontal moves
│       ├── unwindWristJ6.m              # Mid-air J6 unwind to neutral angle
│       ├── retractOutOfView.m           # Retract out of camera FOV
│       ├── flushTCPBuffer.m             # Drains stale TCP bytes before commands
│       └── safeCloseComm.m              # Safe onCleanup Comm_Close wrapper
├── calibration/
│   ├── capture_calibration_photos.m     # Step 1: checkerboard capture
│   ├── detect_table_corners.m           # Step 2: outer table corner detection (P1..P4)
│   ├── compute_table_homography.m       # Step 3: pixel->mm homography & Z/W/P/R save
│   ├── camera_calib.mat                 # Intrinsic camera parameters (cameraParams)
│   ├── table_homography.mat             # Homography (tform) + Z heights & W/P/R
│   └── calibration_photos/              # Checkerboard images for intrinsic calibration
├── tests/
│   ├── test_vision.m                    # Standalone vision test (pips, mm pose, angle)
│   ├── test_pixel_to_mm.m               # Single-domino pixel->mm sanity test
│   └── test_fanuc_comm.m                # RobCOMM connection, motion & gripper test
└── fanuctoolbox/                        # MATLAB TCP/IP mini-toolbox for Fanuc RobCOMM
```

---

## Requirements

- **MATLAB** with:
  - Image Processing Toolbox
  - Computer Vision Toolbox
  - MATLAB Support Package for USB Webcams (`webcam`, `webcamlist`) (on Windows, Image Acquisition Toolbox (`winvideo`))
- **Fanuc M-6iB** running the KAREL **`INITSERVER` (`RobCOMM`)** server on TCP port `4900` (default IP: `192.168.0.230`).

---

## Calibration Guide (Camera + Table)

> If the camera and table have not moved, `calibration/camera_calib.mat` and `calibration/table_homography.mat` are already ready to use. Repeat these steps only after repositioning the camera or worktable.

### Step 1: Intrinsic Camera Calibration (`camera_calib.mat`)
1. Run `calibration/capture_calibration_photos.m` and capture ~15–20 checkerboard photos at varied positions and tilt angles (saved to `calibration/calibration_photos/`).
2. Open MATLAB's **Camera Calibrator** app (`cameraCalibrator`), load the images from `calibration/calibration_photos/`, enter the real square size in mm, and click **Calibrate**.
3. Export `cameraParams` to the Workspace and save it:
   ```matlab
   save('calibration/camera_calib.mat', 'cameraParams');
   ```

### Step 2: Detect the 4 Table Corners (`P1` to `P4`)
1. Place the checkerboard flat on the worktable and **do not move it** until Step 3 is finished.
2. Run `calibration/detect_table_corners.m`.
3. The script displays the 4 extreme inner corners labeled **`P1`, `P2`, `P3`, `P4`** and saves their pixel coordinates to `calibration/temp_checkerboard_corners.mat`.

### Step 3: Record Teach Pendant Coordinates & Generate `table_homography.mat`
1. Jog the robot in `T1` (`WORLD` frame) and touch the closed gripper tip to each corner **`P1`, `P2`, `P3`, `P4`**, recording `[X, Y]` in mm.
2. Touch the top surface of a domino on the table with the gripper vertical and record `Z_domino_top`, `W_vertical`, `P_vertical`, and `R_base`.
3. Update those values in `calibration/compute_table_homography.m` and run it to generate `calibration/table_homography.mat`.

---

## Testing Guide

### A) Fanuc Communication & Gripper (`tests/test_fanuc_comm.m`)
1. On the Fanuc controller: turn **`STEP` OFF**, set a low **Speed Override** (`15%–20%`), and start **`INITSERVER`**.
2. Confirm the controller IP in `tests/test_fanuc_comm.m` (`192.168.0.230`) and run:
   ```matlab
   run('tests/test_fanuc_comm.m')
   ```
3. It reads joints/Cartesian pose, executes the mandatory initial joint move, lifts `+20 mm` in Z, and tests gripper open/close.

### B) Standalone Computer Vision (`tests/test_vision.m`)
1. Place several dominoes on the matte black table and run:
   ```matlab
   run('tests/test_vision.m')
   ```
2. Verify detected pip values (`1`–`5`), `(X, Y)` centers in mm, and world angles.

### C) Simulation Mode (No Robot Motion)
1. In `source/config/createConfig.m`, set `cfg.simulationMode = true;`.
2. Place available pieces (including `[4|2]`) on the **left half** and leave the **right half** empty (or with a horizontal line of pieces).
3. Run `domino_game` from the repository root and press **`[ENTER]`**. Type `q` + `[ENTER]` to exit.

---

## Running the Live Game (`domino_game.m`)

1. Ensure `cfg.simulationMode = false;` in `source/config/createConfig.m`.
2. Park the robot arm outside the camera field of view with pneumatic hoses untwisted.
3. With `INITSERVER` running and a safe speed override (`15%–30%` for initial runs), run:
   ```matlab
   domino_game
   ```
4. **Turn loop:**
   - **Left half:** available pieces (bank).
   - **Right half:** assembly board (inline chain along the robot `Y` axis; initial piece `[4|2]` placed at `X = 710.0 mm, Y = 226.375 mm`).
   - Make your move manually (leaving ~`12 mm` gap between pieces), move your hand clear, and press **`[ENTER]`** for the robot's turn.
   - Type **`q`** + `[ENTER]` to quit and close TCP communication (`Comm_Close`).

### Key Configuration Parameters (`source/config/createConfig.m`)
- `cfg.robotIP` / `cfg.robotPort`: controller IP and port (`'192.168.0.230'`, `4900`).
- `cfg.gripperAngleOffsetDeg`: set to `90.0` if jaws close along domino length (`60 mm`) instead of width (`30 mm`).
- `cfg.initialPiece` / `cfg.initialBoardPosMM`: first piece and `[X, Y]` pose (`[4, 2]` at `[710.0, 226.375]`).
- `cfg.splitFraction` / `cfg.dockingGapMM`: bank/board split (`0.44`) and gap between docked pieces (`12.0 mm`).
- `cfg.zSafe` / `cfg.zPick` / `cfg.zPlace`: safe travel (`~200 mm`), pick, and release heights (derived from `calibration/table_homography.mat`).

---

## Known Limitations

- **Single-plane operation:** In this version both the bank and the board sit on the table surface (`Z_place = Z_pick + 1.5 mm`), so the 5 cm multi-plane height requirement is not demonstrated.
- **Parallax error:** The homography maps the table plane, while the top face of each domino is `30 mm` higher, causing parallax error toward the edges of the image.
- **Camera mount rigidity:** Minor bumps to the table or support frame could slightly shift the camera and introduce small calibration offsets.
- **Lighting & contrast:** Detection relies on strong contrast between white domino faces and the matte black table.
- **Fixed first piece pose:** The initial piece `[4|2]` is always placed at a fixed pose; subsequent placements are computed dynamically from the detected chain.
- **Open-loop pick confirmation:** There is no immediate sensor confirming a successful grasp; the true board state is re-read from the camera on the next turn.

---

## Authors

- **Lucas Ruivo** (ID 118849) - [@lucasruivo](https://github.com/lucasruivo)
- **Pedro Ferreira** (ID 119240) - [@pedromf3](https://github.com/pedromf3)

*MRSI, Industrial Robotics, Department of Mechanical Engineering, University of Aveiro (December 2026).*
