# F1TENTH MPPI: Wall-Distance Racing (No Mapping Runs)

**Goal:** Drive any F1TENTH track fast and safely in real time with MPPI-Generic. The controller uses only a local costmap built from each LiDAR scan. It needs no prior map, raceline or mapping lap.

**Approach:** On every scan, build a car-centered grid with two layers:
1. **Clearance**: distance to the nearest wall, in meters. Drives the wall and crash costs.
2. **Progress**: geodesic distance through free space from the car's position at scan time. A larger value means the car is farther along the track. This layer replaces a raceline.

Upload both layers as CUDA textures and run MPPI against them.

---

## Phase 0: Setup
- [ ] Clone and build MPPI-Generic (`https://github.com/ACDSLab/MPPI-Generic`), and run its tests on the target machine.
- [ ] Install `f1tenth_gym` (with the ROS 2 bridge if you use ROS).
- [ ] Choose the compute target (Jetson Orin NX or Nano, or a laptop GPU) and record it here: ______
- [ ] On a Jetson, run `sudo nvpmodel -m 0` and `sudo jetson_clocks` before every test.
- [ ] Create your own package or folder for the new cost, the dynamics, the costmap builder and the node.

## Phase 1: Dynamics model
- [ ] Write an F1TENTH kinematic bicycle model, or reuse `RacerDubins` with refit parameters.
- [ ] Use the same `OutputIndex` names as `RacerDubinsParams` so the cost can stay generic: `BASELINK_POS_I_X`, `BASELINK_POS_I_Y`, `YAW`, `BASELINK_VEL_B_X`, `BASELINK_VEL_B_Y`.
- [ ] Add limits for steering angle, steering rate and acceleration/braking, plus a first-order steering delay.
- [ ] Test the model in the sim against `f1tenth_gym` for open-loop agreement over about 1 s.
- [ ] (Later) Switch to a dynamic bicycle with a tire model for speeds above about 5 m/s.

## Phase 2: Local costmap builder (CPU, runs once per scan)
- [ ] Choose the grid geometry in the car frame, for example x ∈ [-3, 13] m and y ∈ [-8, 8] m. It must extend at least `v_max × horizon` ahead.
- [ ] Choose the resolution: 0.05 m for clearance, possibly 0.1 m for progress (each texture can have its own resolution).
- [ ] Convert the scan to points. Clip `inf`/NaN ranges to the maximum range.
- [ ] Mark **known free** space by filling the polygon formed by the sensor origin and the scan endpoints (`cv::fillPoly`).
- [ ] Mark **walls**: connect consecutive returns that are less than about 0.3–0.5 m apart with `cv::line`, so the walls have no gaps for the progress layer to leak through.
- [ ] Compute **clearance** with `cv::distanceTransform` (DIST_L2) on the wall mask, multiplied by the resolution.
- [ ] Compute **progress** with 8-connected Dijkstra from the car's cell:
  - [ ] Pass only through cells that are known free and have clearance above the car's half-width.
  - [ ] Add a virtual wall behind the car (cells with x < about -0.2 m within about 1.5 m) so going backward earns no progress.
  - [ ] Set unknown or unreachable cells to 0, so they earn no reward.
  - [ ] Optional: increase the step cost slightly where clearance is low, to keep the car centered.
- [ ] Benchmark on the target CPU: the builder must finish well within one scan period (40 Hz → 25 ms; aim for ≤ 5 ms).
- [ ] Visualize the layers (PNG dumps or an RViz grid) on a few recorded scans and check the walls, gaps and progress gradient by eye.

## Phase 3: GPU cost function (`LocalWallCost`)
Model it on the `MapCost` tutorial: https://acdslab.github.io/mppi-generic-website/2025/06/17/cost-map-in-cost-function.html
- [ ] Use the class pattern `LocalWallCostImpl<CLASS_T, DYN_T, PARAMS_T> : Cost<CLASS_T, PARAMS_T, typename DYN_T::DYN_PARAMS_T>` plus a final non-template-`CLASS_T` class.
- [ ] Add a `TwoDTextureHelper<float>* tex_helper_` member with 2 textures (0 = clearance, 1 = progress).
- [ ] Implement `GPUSetup()` by copying the pattern in `racer_dubins_elevation.cu`:
  - [ ] Call `PARENT_CLASS::GPUSetup()`, then `tex_helper_->GPUSetup()`.
  - [ ] Copy `tex_helper_->ptr_d_` into `cost_d_->tex_helper_` with `cudaMemcpyAsync`.
- [ ] Implement `freeCudaMem()` and `paramsToDevice()`, the latter calling `tex_helper_->copyToDevice()`.
- [ ] Read indices with `O_IND_CLASS(DYN_PARAMS_T, ...)`. Inside a cost, the `O_INDEX` macro does not resolve.
- [ ] Write the `computeStateCost` terms, all in `float`:
  - [ ] **Footprint**: model the car as 2–3 circles along its body (rear, middle, front).
  - [ ] **Wall cost**: for each circle, `d = clearance − r`, then `wall_coeff * expf(-d / wall_decay)`.
  - [ ] **Crash**: if `d < 0`, set `crash_status[0] = 1`. While the crash flag is set, add `crash_coeff` to every remaining step without branching.
  - [ ] **Progress**: `-progress_coeff * progress(x_t)`. Negative costs are fine in MPPI.
  - [ ] **Over-speed cap**: `speed_coeff * max(0, v - v_max)²`.
  - [ ] **Slip**: `slip_coeff * atan2(vy, max(|vx|, 0.5))²`.
- [ ] Write the `terminalCost` terms:
  - [ ] A larger progress reward.
  - [ ] **Braking feasibility**: a penalty when `v² / (2·a_brake) > clearance(x_T)`, so the car can always stop within the space it has seen.
- [ ] Add a host-side `updateMap(LocalMap&)` that does the following:
  - [ ] Calls `updateTexture(i, data, extent)`. Data is **row-major** (`row * width + col`, rows = y), so pass `column_major = false`. The texture is reallocated only when the extent changes.
  - [ ] Calls `updateOrigin(i, …)`, where the origin is the world position of the grid's **corner**, not its center.
  - [ ] Calls `updateRotation(i, …)` with Rz(−yaw_at_scan) rows. With these, rollouts query in the odom frame and the grid can stay aligned with the car.
  - [ ] Calls `updateResolution(i, res)` and `enableTexture(i)`.
  - [ ] Calls `tex_helper_->copyToDevice(true)`.
- [ ] Check the texture defaults: linear filtering, normalized coordinates and **clamp** addressing. Consider switching clearance to border mode with border value 0 (`updateAddressMode`, `updateBorder`), so anything outside the grid counts as a wall.
- [ ] Write a CPU unit test that runs `computeStateCost` (host version) on hand-made grids: a straight corridor, a 90° turn, and a car facing a wall.

## Phase 4: Real-time loop
- [ ] **Threading rule:** `TextureHelper::copyToDevice` is not thread-safe (the source has a `TODO lock the buffer`). Do every texture-helper call on the **control thread**.
  - [ ] The scan callback builds a `LocalMap` and swaps it into a mutex-protected "latest" slot.
  - [ ] Each control tick, take the latest map if one is new, call `updateMap`, then call `computeControl`.
- [ ] Run the control timer at a fixed rate (start at 50 Hz). Do not drive it from sensor callbacks.
- [ ] Use a dedicated CUDA stream for the controller, cost, dynamics and texture helper.
- [ ] No allocations in the loop. The only per-tick copies should be the state and the map upload.
- [ ] Get the state from odometry (wheel + IMU EKF) in the **odom frame**, which is continuous and needs no map.
- [ ] **Latency compensation:** before each solve, predict the state forward by (state age + solve time + actuator delay) using the controls already sent.
- [ ] **Warm start:** call `slideControlSequence(steps)` each tick and set `num_iters = 1`.
- [ ] **Watchdog:** if a solve overruns or the state or scan goes stale, play the rest of the previous control sequence for a few ticks, then brake.
- [ ] Publish the rollout and costmap visualization at a low rate from another thread, or turn it off during runs.
- [ ] ROS 2 setup:
  - [ ] Separate the node and executor.
  - [ ] Use best-effort, depth-1 QoS on the scan and state topics.
  - [ ] Pin the control thread to a core with `SCHED_FIFO` priority.

## Phase 5: Tuning in the sim
- [ ] Starting parameters:
  - [ ] dt 0.04–0.05, 25–35 timesteps (about 1–1.5 s horizon).
  - [ ] 1024–2048 rollouts.
  - [ ] Noise std of about 0.3–0.5 rad on steering and about 0.3–0.5 on throttle.
- [ ] Benchmark the block size (BDIM_X 32 vs 64, for example) and the combined vs split rollout kernel, and keep the fastest.
- [ ] Log solve time **p50 / p99 / max**. Target: **p99 < 10 ms** at 50 Hz.
- [ ] Profile once with `nsys` and confirm there are no unexpected memcpys or syncs.
- [ ] Tuning order:
  1. [ ] Wall and crash weights: achieve clean, slow laps with zero crashes.
  2. [ ] Progress weight: raise it until the car cuts corners without touching the walls.
  3. [ ] `v_max`: raise it in steps.
  4. [ ] Slip and braking-feasibility weights: stabilize high speed.
  5. [ ] λ (temperature): tune it together with the overall cost scale.
- [ ] Test on at least 3 different sim maps, including one with a hairpin and one with a long straight, to confirm the setup generalizes.

## Phase 6: Real car
- [ ] Measure the actual end-to-end latency (scan → command → wheels) and enter it in the latency compensation.
- [ ] Fit the dynamics parameters from logged driving data.
- [ ] Start with `v_max` around 2 m/s and raise it after each set of clean laps.
- [ ] Test small LiDAR gaps and reflective or black barriers, and adjust the wall-joining distance if the progress layer leaks.
- [ ] Record bags of every run for offline replay of the costmap builder.

## Done when
- [ ] Clean laps on unseen sim tracks with no prior map.
- [ ] Solve p99 < 10 ms on the target hardware.
- [ ] Clean laps on the real track at the target speed: ______ m/s

---

### Reference: what was checked in the MPPI-Generic source
- `TwoDTextureHelper<DATA_T>`: `updateTexture`, `updateOrigin`, `updateRotation`, `updateResolution`, `enableTexture`, `copyToDevice`, `queryTextureAtWorldPose`.
- Updates go into a CPU-side buffer and are applied when `copyToDevice()` runs. `setExtent` reallocates only when the size changes.
- World → texture conversion: `R · (p − origin) / resolution / extent`, with normalized coordinates.
- Example of a class that owns a texture helper on the GPU: `include/mppi/dynamics/racer_dubins/racer_dubins_elevation.cu`.
- The crash cost pattern follows `include/mppi/cost_functions/autorally/ar_standard_cost.cu`.
