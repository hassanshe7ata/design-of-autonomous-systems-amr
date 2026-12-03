# AMR Project — Status & Retrospective Report

**Course:** MCT443 (Design of Autonomous Systems)
**Stack:** ROS 2 Jazzy + Gazebo Sim (gz) + Python (rclpy, NumPy, OpenCV)
**Workspace:** `/home/hassan-m-shehata/Desktop/Design of Autonomous Systems/project`
**Report date:** Fri Dec 04 2026

---

## 1. Executive summary

- **Task 1 (Mission 1: lane following)** — working in simulation. Single dark-red floor lane marked by two black tapes; the camera + largest-gap detector + PID controller keeps the robot centered and stops cleanly at lane end. Verified end-to-end for `start_y` offset convergence.
- **Task 2 (Mission 2: obstacle avoidance + lane switching)** — not started. No two-lane world, obstacle detection, lane-shift logic, or `mission2.launch.py` yet.
- **M4 (micro-ROS hardware firmware)** — not started.
- **Environment simplification** — in progress. `package.dsv` is missing `local_setup.*` hooks, so `source install/setup.bash` alone does not put `amr_robot` on `AMENT_PREFIX_PATH`. Manual exports are still required per shell. Fix plan (`build.sh` + `package.dsv` repair) is ready but not implemented.
- **Open bug** — `start_yaw` wrong-direction steering: when spawned with `start_yaw:=+0.1`, perception is correct (lane detected on the expected side) but the controller steers the wrong way / pegs at the limit. Reproduced identically under both PID and pure-pursuit controllers. Root cause unresolved.
- **Version control:** none — no `.git` repo exists; no rollback history.

---

## 2. What is completed

### 2.1 M1 — Kinematics / bring-up (verified)
- URDF: chassis ~30×24×16 cm, two driven cylinder wheels (d=8 cm), ball caster; `gz_ros2_control` plugin creates `controller_manager` inside Gazebo.
- Controllers: `joint_state_broadcaster` + `diff_drive_base_controller` active.
- Odom + TF (`odom`→`chassis`) verified against Gazebo ground truth (`/world/amr_world/dynamic_pose/info`).
- Spawn works via `ros2 run ros_gz_sim create` into namespace `amr`.
- `drive_test.py` helper: publishes live-stamped `TwistStamped` cmd_vel, waits for `/clock`, always stops on exit.

### 2.2 M2 — Perception + control (verified)
- **`lane_detector.py`**: crops lower ROI (`ROI_TOP_FRACTION=0.40` → lower 60%), black-tape mask (`BRIGHTNESS_THRESHOLD=60`), per-column dark-pixel counts, splits supported columns at the **largest gap** → two tape groups. `lane_center = (left_x + right_x)/2`; `error = (lane_center − cx)/cx`, normalized to `[-1,1]` (`e>0` = lane right of image center). Holds last error for `INVALID_HOLD_FRAMES=5` then publishes `NaN` (lane LOST → PID stops). Publishes `/amr/camera_debug` annotated image.
- **`pid_controller.py`**: EMA on P/D terms, per-tick `dt` clamped to `[0.5,2]×` nominal, NaN/±inf rejection, stale-timeout stop, warmup hold, anti-windup integral clamp. Gains (as-built snapshot): `Kp=0.63`, `Ki=0.005`, `Kd=1.20`, `v=0.9634 m/s`, `STEER_LIMIT=1.0`, `CONTROL_RATE=20 Hz`.
- **`pure_pursuit_controller.py`**: no-D-term alternative steered toward lane bearing; gated via `controller:=pid | pure_pursuit` launch arg.
- Mission verified for `start_y:=+0.1` offset convergence (~15 s to center, err holds ~0 for full lane, NaN stop at x≈4.7).

### 2.3 World (`amr_world.sdf`)
- Dark-red floor `0.45 0.0 0.0`, 14×4 m, top at z=0, covers x∈[−7,7] (fixes earlier 4×14 floor where robot drove off at x≈2).
- Two black tape lines 10 m long (x=−5..+5), 5 cm wide, inner edges at y=±0.20 → 40 cm lane.
- **Grey corridor walls at y=±1.0 m** (backlog C): 14 m long, 0.05 m thick, 0.5 m high, static, with collision. Built, installed, `gz sdf -k` = Valid. **User visual verification pending.**

### 2.4 Mission 1 launch (`mission1.launch.py`)
- Headless default (`gz sim -s --headless-rendering`); `gui:=true` opens GUI window.
- Snap GTK/GIO/env overrides (`GTK_PATH`, `GIO_MODULE_DIR`, `GSETTINGS_SCHEMA_DIR`, `LOCPATH`, `GTK_IM_MODULE`, `GTK_EXE_PREFIX`) to prevent Snap `libpthread` crash.
- Launch args: `gui`, `enable_pid`, `controller`, `start_x/y/z/yaw`.
- Two controller nodes gated by `enable_pid:=true` and `controller:=pid|pure_pursuit`.

### 2.5 Docs
- `docs/SYSTEM_PLAN.md`: milestones, architecture, world description, known issues, next steps.
- `docs/COMMANDS.md`: manual bring-up (7 steps), launch usage, drive test, odometry/TF/ground-truth checks, camera viewer (Snap env fix), notes. Contains a **Camera viewer** section (rqt_image_view on `/amr/camera_debug`) and host-level DDS multicast route note.

### 2.6 Camera viewer fix (verified)
- `rqt_image_view` on `/amr/camera_debug` (~28–30 Hz) works after stripping only `/snap/` entries from `LD_LIBRARY_PATH` plus the GTK env block. **Never `unset LD_LIBRARY_PATH`** wholesale (breaks `rclpy`: `librcl_action.so` missing).

---

## 3. What was tried and failed / reverted

| Attempt | Result | Notes |
|---------|--------|-------|
| Cascade PID (odom heading + vision) | ❌ malfunctioned lateral shift | Fully reverted |
| Pure pursuit under `start_yaw` | ❌ same wrong-direction behavior | Confirms bug is not PID-specific |
| Headless sim for yaw-bug diagnosis | ❌ useless | Frozen camera, `dark_px=0`, all-NaN lane_error |
| colcon/ament instrumentation (sitecustomize patches) | ❌ failed | Permissions / recursion; cleaned up `~/.local/...` artifacts |
| sudo patch of system `colcon_ros` | ❌ blocked | Permission denied; no sudo for system files |

---

## 4. Open issues (should still be done)

### P0 — Environment hook (blocking daily workflow)
**Problem:** `install/amr_robot/share/amr_robot/package.dsv` contains only `cmake_prefix_path` / `ros_package_path` / `pkg_config_path` hooks — **no `local_setup.*` lines**. ament generates correct `local_setup.*` lines in `build/.../ament_cmake_environment_hooks/package.dsv`, and cmake install briefly copies them, but colcon's `create_environment_scripts` overwrites `package.dsv` without them. The ament_cmake post-build step that should re-add `local_setup.*` is not effective during real `colcon build`.

**Consequence:** every fresh shell needs manual exports:
```bash
export AMENT_PREFIX_PATH="<ws>/install/amr_robot:/opt/ros/jazzy"
export ROS_PACKAGE_PATH="<ws>/src:/opt/ros/jazzy/share"
```
otherwise `ros2 pkg prefix amr_robot` / `ros2 run amr_robot ...` fail.

**Fix plan (approved, not yet implemented):**
1. Repair `package.dsv` content to prepend the four `local_setup.*` lines.
2. Make it durable across rebuilds via a `build.sh` wrapper (`colcon build` + re-apply `package.dsv` fix) — no sudo.
3. Verify in a clean shell: `source install/setup.bash` → `ros2 pkg prefix amr_robot` prints install prefix with zero manual exports.

### P0 — `start_yaw` wrong-direction steering (open bug)
**Symptoms:** `start_yaw:=+0.1` → yellow tape is right of center (`e≈+0.12`, confirmed), controller commands left (`angular.z<0`) and pegs at `STEER_LIMIT`. `start_y:=+0.1` works correctly with the same sign convention — so it is **not** a global sign flip, and **not** the D-term (pure pursuit, no D-term, fails identically).

**Needs:** GUI numeric sample from user: first `lane_error` values + `angular.z` + whether the first physical turn matches the yellow-line side. Headless testing cannot reproduce (frozen camera).

### P1 — Wall visual verification
Grey walls at y=±1.0 are built/installed/valid SDF; user still needs to confirm they appear in the Gazebo GUI and block corridor exit as expected.

### P1 — Environment simplification (not implemented)
- `project/env.sh`: source setup.bash + Snap `LD_LIBRARY_PATH` strip + GTK env block + AMENT_PREFIX_PATH belt-and-suspenders warning.
- Camera wrapper (e.g. `project/camera.sh` → `rqt_image_view /amr/camera_debug`).
- Guarded `.bashrc` auto-source snippet (new login shell gets `amr_robot` on prefix path).
- `COMMANDS.md` env block rewrite → `source env.sh`.

### P2 — Backlog items (not started)
- (A) ROI `0.40` → `0.27`.
- (B) Odom-based mission finish / search logic.
- (D) Docs updates: PID gains in `COMMANDS.md` are stale (lists Kp=0.45/Kd=0.8; actual code Kp=0.63/Kd=1.20); `SYSTEM_PLAN.md` still says "orange floor" (now dark red); add `start_yaw` caveat.

### P3 — Not started
- Task 2 / Mission 2: two-lane world, obstacles at 4 m (right) and 8 m (left), obstacle detection, lane-shift logic, `mission2.launch.py`.
- M4: micro-ROS / hardware firmware.

### Host (machine-specific, not project)
- Snap VSCode terminals inject Snap GTK/`libpthread` → crashes (mitigated per-terminal via env strip; `env.sh` pending).
- Sudo password `<removed>` appeared in a pasted transcript — needs rotation; never record passwords in docs/chat.
- DDS multicast route needed after reboot (`sudo ip route add 224.0.0.0/4 dev <NIC>`); not persistent.
- Dual/zombie `gz sim` breaks `/clock` — kill by explicit PID before launches.
- No git repo — no history/rollback.

---

## 5. Key file inventory (as-built snapshot)

| File | Purpose |
|------|---------|
| `src/amr_robot/scripts/lane_detector.py` | Camera → `/amr/lane_error` (+ `/amr/camera_debug`) |
| `src/amr_robot/scripts/pid_controller.py` | `/amr/lane_error` → `/amr/.../cmd_vel` (PID, default controller) |
| `src/amr_robot/scripts/pure_pursuit_controller.py` | Same I/O, no-D-term alternative (`controller:=pure_pursuit`) |
| `src/amr_robot/scripts/drive_test.py` | Stamped cmd_vel helper for manual drive tests |
| `src/amr_robot/launch/mission1.launch.py` | One-shot bring-up: gz sim + rsp + spawn + controllers + lane controller |
| `src/amr_robot/worlds/amr_world.sdf` | Dark-red floor + two black tapes + grey walls at y=±1.0 |
| `src/amr_robot/CMakeLists.txt` | Installs scripts + `launch config urdf worlds` dirs |
| `src/amr_robot/package.xml` | `ament_cmake` build type |
| `src/amr_robot/config/amr_diff_drive.yaml` | diff_drive_base_controller params (linear cap 0.5 m/s) |
| `src/amr_robot/urdf/amr_robot.urdf` | Robot URDF (absolute config path — portability issue) |
| `docs/SYSTEM_PLAN.md` | Milestones + architecture (stale: floor color, PID gains) |
| `docs/COMMANDS.md` | Manual bring-up + camera viewer + notes |
| `install/amr_robot/share/amr_robot/package.dsv` | **Broken**: missing `local_setup.*` lines (env root cause) |
| `install/amr_robot/share/amr_robot/local_setup.dsv` | Correct, sources `environment/ament_prefix_path.sh` + `path.sh` — never reached |

---

## 6. Recommended next sequence

1. **`build.sh` + repair `package.dsv`** → verify clean-shell `ros2 pkg prefix amr_robot`.
2. **Create `env.sh` + camera wrapper** → test each step individually.
3. **Guarded `.bashrc` auto-source** → new login shell has workspace on prefix path.
4. **Rewrite `COMMANDS.md` env section** → `source env.sh` / `./build.sh` / `./camera.sh`.
5. **`start_yaw` diagnosis** — user runs GUI with `start_yaw:=0.1`, captures first `lane_error` + `angular.z`.
6. **Wall visual check** (user confirms y=±1.0 walls in GUI).
7. **Backlog A/B/D** (ROI, odom finish/search, docs refresh).
8. **Task 2 / Mission 2** + **M4 micro-ROS**.

---

## 7. Naming note

This report lives at `docs/PROJECT_STATUS.md`. It is a snapshot of the code on disk (not stale comments). Keep `SYSTEM_PLAN.md` for forward-looking milestones and `COMMANDS.md` for runnable commands; this file is the "what happened / what's open / what's next" record.
