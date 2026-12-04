# System calibration: camera, belt and robot

This guide calibrates the whole pick system so the robot picks up parts that the D455 camera sees on the moving belt.

There are three things to calibrate, in this order:

| # | What | Gives | Saved in |
|---|---|---|---|
| A | **Belt plane** (camera only) | the height of each part above the belt | `scripts/plane_live.json` |
| B | **Belt travel** (robot + encoder) | mm of belt per encoder pulse, and the belt direction in robot coordinates | `scripts/cam2robot_session.json` |
| C | **Camera → robot transform** (camera + robot + encoder) | the 4×4 matrix `T`, which turns a camera point into a robot point | `scripts/cam2robot.json` |

How the pieces combine at runtime:

```
p_robot(E) = T · p_cam + belt_mm_per_count · (E − E_capture)
grab Z     = belt_z_mm + part height (from A)
```

`E` is the PLC's running pulse total and `E_capture` is its value when the frame was taken.

Python commands below are run from `D:\da\WPF_App\linux_port\scripts`, using `D:\da\.venv\Scripts\python.exe`. Below, `py` is short for that full path.

---

## 0. Before you start (one time)

**Hardware**
- **Camera mount:** the D455 must be bolted rigidly. If it moves even slightly later, you have to redo A and C.
- **USB link to the PLC:** it should survive the drives switching on. Use a USB isolator, ferrites, and a common earth point (see the earlier EMI notes). A dropout during runtime loses GPIO commands.
- **Encoder (E6B2-CWZ6C, 1000 P/R, running on the belt):** it is wired to the PLC's high-speed counter.

**PLC program**
- **Running-total register:** add a **32-bit total that is never reset**. Each time the RPM window closes, add that window's pulse count to it, using a signed add so reverse travel counts down.
- **How to read it:** during calibration, watch it online in GX Works. This is the "encoder count" that the script asks you for.

**Robot**
- **IPC:** start the controller with `sudo ./main` on the IPC (`/mnt/sda1/Program`), or let `bootlocal.sh` start it. Don't run two copies.
- **GUI:** open the GUI and click Connect. Run Home, then check that the GUI shows X = 400, Y = 0, Z = 150.
- **Tool:** fit a **pointed tool exactly on the axis of joint 4**. Keep **Theta the same** for every touch, in step B and step C.
- **Safety:** the drives are enabled while you touch points. Use small jog steps, and keep the E-stop within reach.

**Camera settings**
- **`scripts/d455.json`:** finish this in RealSense Viewer before you start. A, C and the runtime service all load it. If you change it later, redo A and C.

---

## A. Belt plane (part height)

The camera measures the empty belt surface once. After that, it measures each part's height relative to that surface.

1. **Start the camera service:**
   ```
   py camera\camera_service.py
   ```
2. **Open the window:** in the GUI, go to **Window > Camera**, then the **Tách vật** tab.
3. **Clear the belt:** inside the green ROI box, the belt must be **empty**, with no parts and no hands.
4. **Calibrate:** click **Hiệu chỉnh băng tải** and confirm. It collects 30 frames (about 1 s) and saves `plane_live.json`.
5. **Check the result:** the status line shows the distance (about 408 mm), the tilt (about 2°), and the RMS.
   - **Drift:** "trôi" (drift) should stay near 0 mm.
   - **Height:** a part of known height should read within 1–2 mm.

You can also do this without the GUI: run `py live_max_height.py` and press **C**.

**Redo A** if the camera moves, if `d455.json` changes, or if the drift warning appears (more than 3 mm).

---

## B. Belt travel (mm per pulse, direction)

> **Stop the camera service first** (Ctrl+C). The calibration script opens the D455 itself, and only one program can use it at a time. Step B doesn't use the camera, but step C does.

```
py camera\calibrate_cam2robot.py belt
```

For each measurement (do it on the **left, middle and right** of the belt):

1. **Mark the belt:** put a thin mark on the belt, for example a cross drawn on tape.
2. **First touch:** jog the tool tip onto the mark. Type the **X Y Z shown in the GUI**, then the **encoder count**.
3. **Move the belt:** lift the tool, run the belt **at least 300 mm** in its normal direction, then stop.
4. **Second touch:** touch the same mark again and type X Y Z and the encoder count.

**Pass criteria** (the script prints all of these):
- **Consistency:** mm per pulse from the separate measurements agrees within **0.5%**.
- **Direction:** the belt direction is within **5°** of the robot's Y axis.
- **Belt Z:** the "Z mặt băng tải" (belt surface Z) value is reasonable. It's used as the belt surface Z for grabbing.

**Redo B** if the encoder wheel, the belt or its tension changes, or if the measurements disagree by more than 0.5%. Then redo the `fit` in C. You don't need new captures.

---

## C. Camera → robot transform

**1. Print the target (one time):**
```
py camera\calibrate_cam2robot.py target
```
- **Print:** print `cam2robot_target.png` at **100%**. It has 6 ArUco markers, each with 4 tick marks pointing at its centre.
- **Mount:** glue it flat onto a stiff board. The printed size doesn't need to be exact.
- **Optional:** put one extra marker on a 20–50 mm block. It improves accuracy in the height direction.

**2. Collect placements.** For each placement (use any name, e.g. `giua`, `trai`, `phai`, `xoay`):

a. **Camera capture:** with the belt **stopped**, put the board on the belt **inside the camera's ROI**, then run:
   ```
   py camera\calibrate_cam2robot.py camera giua
   ```
   A live window shows the detected markers. Press **SPACE** to capture (median of 30 frames). Then type the encoder count.

b. **Robot touches:** run the belt until the board is in the robot's reach, then **stop** it. Don't touch the board on the belt. Run:
   ```
   py camera\calibrate_cam2robot.py robot giua
   ```
   Type the encoder count. Then, for each marker, touch the tool tip to **where the 4 ticks point** and type the GUI's X Y Z. Press Enter to skip a marker.

Do **at least 3 placements**: left, middle and right of the belt. Rotate the board between them, and include the raised marker if you made one. `py camera\calibrate_cam2robot.py status` shows what you have collected so far.

**3. Fit:**
```
py camera\calibrate_cam2robot.py fit
```

**Pass criteria:**
- **Overall error:** RMS **≤ 2 mm**.
- **Suspect points:** no point is marked "nghi sai" (suspect, more than 5 mm off). Fix any marked point with `robot <name>`: press Enter to keep each value that's already right and type only the corrected one. Then fit again.
- **Cross-check:** each placement's error, when the fit uses only the other placements, is close to the overall RMS. One placement that is much worse than the others means a moved board or a misread count in that placement. Redo that placement.

The fit writes **`scripts/cam2robot.json`**.

**4. Check with a new placement:**
```
py camera\calibrate_cam2robot.py check
```
1. Capture the board at a new position and type the encoder count.
2. Run the belt into reach and stop.
3. Type the current count. The script prints the predicted X Y Z for each marker.
4. Touch the markers and compare with the GUI. The difference should be **within about 2 mm**.

**Redo C** (all placements, then fit) if the camera moves, if `d455.json` changes, or if the robot's zero or Home position changes.

---

## D. Final check at belt speed (after runtime integration)

`camera_service.py` sends parts in robot coordinates once `scripts/cam2robot.json` exists (see `camera/robot_link.py`). Each part is sent **once**, on the last frame it is fully inside the ROI.

1. **Start everything:** the IPC, then the GUI (it listens on port 7500), then:
   ```
   py camera\camera_service.py
   ```
   It should print `[ROBOT] cam2robot.json: ...` at startup and `[ROBOT] Da ket noi GUI` once a part is sent.
2. **Hover, don't grab:** by default the service sends **Z = part top + 5 mm** (part top = `belt_z_mm` + measured height; `GRAB_DZ_MM` in `robot_link.py`, or `--grab-dz`). In the GUI, turn the gripper GPIO off for PICK. Check that the tool rides about 5 mm above every part, including parts of different heights. `--z 130` still sends a fixed Z instead.
3. **Run the belt** with one part (or a block with a marker on top) and start the GUI program. The robot should meet the part and follow it.
4. **Tune `trim_mm`:** if the tool is consistently ahead of or behind the part along the belt, restart with `--trim <mm>` (positive = further along the belt's travel direction). An error across the belt, or one that changes with speed or lane, is not a trim problem; check the belt speed shown in `GET /status` → `robot.belt_speed_mm_s`.
5. **Angle:** if the tool angle is off by a constant, set `THETA_OFFSET_DEG` in `robot_link.py`.
6. **Grab:** once hovering looks right, lower the grab point and turn the gripper GPIO back on:
   ```
   py camera\camera_service.py --trim <mm> --grab-dz -8
   ```
   `--grab-dz` is the grab Z relative to the part's top surface: negative = into the part (jaw fingers around the part), about −1 to −3 for a suction cup that should just compress. Lower it in small steps. The service never sends a Z lower than `belt_z_mm` + 2 mm (`GRAB_MIN_ABOVE_BELT_MM`); it prints `CANH BAO ... Z gap` (warning: grab Z) when it clamps.
   Each send prints `Z <grab> (mat tren <top>)`; compare the top with the real part to check the camera height.

The first part after startup has no measured belt speed yet, so the GUI uses its own Vx/Vy belt setting for it.

---

## Programs and files at a glance

| Program | Where | Used in |
|---|---|---|
| `sudo ./main` | IPC | all steps (robot coordinates, jogging) |
| DUC_GUI (`dotnet run` in `linux_port`) | PC | all steps (X Y Z display, jog, plane calibration button) |
| GX Works (online monitor) | PC | B and C (running pulse total) |
| `camera\camera_service.py` | PC | A, and at runtime. **Stop it during B and C.** |
| `camera\calibrate_cam2robot.py` | PC | B and C (`target`, `belt`, `camera`, `robot`, `fit`, `check`, `status`) |
| `live_max_height.py` | PC | A (optional, without the GUI) |

| File (in `scripts/`) | Contents | Recreated by |
|---|---|---|
| `d455.json` | camera settings | RealSense Viewer export |
| `plane_live.json` | belt plane | A |
| `cam2robot_session.json` | raw calibration data (belt measurements, placements) | B and C, added to step by step |
| `cam2robot.json` | **final result:** `T`, `belt_mm_per_count`, `belt_z_mm`, errors | `fit` |

## When to recalibrate

| Event | Redo |
|---|---|
| Camera bumped or remounted | A + C |
| `d455.json` changed | A + C |
| Encoder wheel, belt or tension changed | B, then C `fit` (the existing captures still work) |
| Robot zero or Home changed, or a joint encoder replaced | C |
| Drift warning in the camera window (more than 3 mm) | A (and C if the camera may have moved) |

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Khong tim thay D455` (D455 not found) | `camera_service.py` is still running, or the USB 3 cable or port is wrong |
| A marker is missing from the capture | glare on the print, the marker is too small or too blurred, or depth is missing on it. Tilt the board slightly or improve the lighting. |
| `E_b = E_a` | the belt didn't move, or the PLC register isn't accumulating |
| Belt measurements disagree by more than 0.5% | the encoder wheel slips on the belt, or a count was misread |
| One placement has a much larger error | the board moved on the belt between capture and touches, or a wrong encoder count was typed |
| Every point is off by the same amount along Y | the belt travel is wrong: check `mm_per_count` and the encoder counts |
