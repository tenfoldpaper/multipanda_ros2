---
venue: ICRA
year: 2026
repo: tenfoldpaper__multipanda_ros2
url: https://github.com/tenfoldpaper/multipanda_ros2
commit: 44076f1
paper: "Bridging the Sim-to-Real Gap with multipanda_ros2: A Real-Time ROS 2 Framework for Multimanual Systems"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: "tools/Dockerfile works (built with 2 jobs instead of nproc; it holds the dependencies only, the workspace is built afterwards)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/mpanda_demo.py, docker/patches/measure.patch, docker/patches/headless.patch, docker/patches/optional_create_ros_interfaces_once.patch, docker/patches/optional_clean_shutdown.patch
base_image: ros:humble (through the authors' tools/Dockerfile)
gpu_required: "no"
data: none (MuJoCo simulation; the paper's real-robot recordings are not published)
demo: "headless MuJoCo simulation of the single, dual and garmi set-ups: control rate, loop time of the five conditions of Fig. 3b, controllet switching delay (50 trials), all controllers of the simulation configs"
run_command: "docker build -t multipanda_ros2:upstream tools && docker build -t multipanda_ros2:demo -f docker/Dockerfile.demo --build-arg BASE=multipanda_ros2:upstream . && docker run --rm multipanda_ros2:demo"
result: partial
result_detail: "Simulation half only, shared host without real-time kernel. Last run of the tables FAIL: loop time NF 32.7 us mean / 23 us median (limit 25), other conditions 90-442 us, within 2x of Fig. 3b (up to 2.3x in a later run on a busier computer); switching 2.51 ms (paper 2.117 +- 0.493), but 2.43-5.07 ms over four runs, 2 of 4 within the 2.61 ms limit; single arm 1000 Hz, shipped dual-arm and garmi models 500 Hz; all 17 controllers and 20/20 switches work. Sim-to-real results (Figs. 4-6) not testable: no robot, no recordings, force controllers not in the repository"
fixes: "submodule mujoco_ros_pkgs fetched at the recorded commit; headless mode never answers controller_manager (issue #10), fixed with a short variant of the authors' own suggestion; timers added by a patch (the authors' commented logging block plus switching time stamps); 1 ms copy of the dual-arm model for the 1 kHz tests; optional tested fix that cuts the time the control loop is blocked in a switch from about 2-3 ms to about 0.1 ms"
image_size: 7.35 GB
build_minutes: 25
work_minutes: 80
date: "2026-12-23"
---

## Summary

`multipanda_ros2` runs the same `ros2_control` controllers on real Franka Panda arms and in MuJoCo. There is no robot
here, so only the simulation and the timing of the control code were tested. Everything builds and all controllers of the
three simulation set-ups work. In the runs of the tables the control loop times follow Fig. 3b within a factor 2, but the lightest
condition misses the paper's "less than 25 us" in the final run. The switching delay is close to the paper's in two runs and
above the limit in two others. The result is **partial**: the pre-set criterion failed in the final run, and the main
sim-to-real results (Figs. 4-6) cannot be tested.

## Repository

- 28 packages with the submodule `mujoco_ros_pkgs` (the authors' fork, commit `b3a65f3`); libfranka 0.9.2, MuJoCo 3.2.0.
- The multi-mode controller (MMC) holds "controllets" and switches between them through a service.
- Not in the repository (branches `humble`; file names of `jazzy`): the unified force-impedance controllers of tasks 4 and 5,
  the modified force controller of task 3, the identified inertial parameters (Fig. 6), the circular-field planner, and any
  recorded data.
- Issues read: 2, 6 (open), 1, 3, 4, 8, 10, 12 (closed). Issue #10 (headless) matters here.

## Steps

1. Paper read (text and page image of Figs. 3-6). Criterion written before the build, never changed:
   - P1: single arm as shipped, 1000 updates per simulated second (+-1%), real-time factor >= 0.95.
   - P2 (Fig. 3b): NF < MA < CA < CA+MA, NF mean < 25 us, all < 1000 us, each mean within a factor 2 of the bar.
   - P3 (Sec. VI-A): mean switching delay of 50 trials <= 2.61 ms (paper mean + 1 SD), dual arm with a 1 ms step.
   - P4: the controllers of the simulation configs activate without NaN or crash; all switches are accepted.
2. `tools/Dockerfile` builds unchanged except for `--parallel 2` instead of `$(nproc)` (host limit). `./run` was not used: it
   needs `--privileged`, the host network and a display.
3. The workspace builds with `colcon build` in Release (28 packages, no error).
4. `headless:=true` without a patch: `Could not successfully call service /controller_manager/list_controllers after 3
   attempts`, as in issue #10. `headless.patch` is a short variant of the authors' answer there.
5. First runs: switching 5.07 ms (FAIL). In the first loop run my goal publisher sent a wrong orientation (the simulation
   reports the flange frame, without the 45 degree hand rotation), so the controllet rejected the goals and the arms stood still.
   That was an error of my driver; it was corrected and the run is listed below as run A.
6. Time stamps were added around the lock in the switch callback. They showed that the control loop is blocked for most of the
   delay. A small fix was written and tested twice (see below).

## Result

Final run (load average 9-13 on 16 threads):

```
[demo] rate single: 1000.0 updates per simulated second, real-time factor 1.000 (load 11.0)
[demo] rate dual_shipped: 500.0 updates per simulated second, real-time factor 1.000 (load 9.4)
[demo] rate dual_1khz: 1000.0 updates per simulated second, real-time factor 1.000 (load 9.4)
[demo] criterion rate: PASS
[demo] criterion loop: FAIL
[demo] switch dual_1khz: 50 trials, mean 2.505 ms, sd 0.790, min 1.490, max 4.601, ...
[demo] criterion switch: PASS
[demo] criterion controllers: PASS
[demo] RESULT: FAIL {'rate': True, 'loop': False, 'switch': True, 'controllers': True}
```

**Loop time (Fig. 3b)**, mean / median in us, 30000 cycles each. The paper's values are read from the bars.

| Condition | Paper | Run A (goals rejected) | Run B | Run C (final) |
| --- | --- | --- | --- | --- |
| NF (no feature) | 17 (text: < 25) | 31.6 / 22 | 23.3 / 18 | 32.7 / 23 |
| CA (collision avoidance) | 214 | 388.2 / 389 | 349.3 / 371 | 412.0 / 400 |
| MA (manipulability) | 81 | 116.4 / 105 | 103.1 / 101 | 112.4 / 103 |
| CA+MA | 250 | 484.7 / 482 | 418.0 / 461 | 441.9 / 450 |
| C-MA (coupled) | 84 | 116.2 / 105 | 99.0 / 99 | 89.8 / 88 |
| P2 | | FAIL (NF) | PASS | FAIL (NF) |

The order NF < MA < CA < CA+MA is the paper's in all runs. C-MA and MA are close to each other, in the paper and here, and
their order changes between runs. At least 99.2% of the cycles stay below 1 ms. Single cycles reached 32 ms; this host
has no real-time kernel and four other jobs were running.

**Switching delay** (Sec. VI-A: 2.117 +- 0.493 ms; abstract: "<= 2 ms"), 50 trials between the dual and the coupled controllet:

| Run | 1 ms step: mean +- SD (ms) | Loop blocked (ms) | P3 | Shipped 2 ms step (ms) |
| --- | --- | --- | --- | --- |
| 1 | 5.070 +- 2.421 | not measured | FAIL | 4.631 +- 1.633 |
| 2 | 2.426 +- 0.653 | 2.194 | PASS | 2.920 +- 1.292 |
| 3 | 3.240 +- 0.998 | 3.115 | FAIL | 6.136 +- 3.545 |
| 4 (final) | 2.505 +- 0.790 | 2.283 | PASS | 2.139 +- 0.747 |
| optional fix, 1 | 1.190 +- 1.560 | 0.071 | PASS | 1.830 +- 1.783 |
| optional fix, 2 | 1.202 +- 1.251 | 0.144 | PASS | 1.409 +- 1.090 |

No run without the fix has a mean of 2 ms or less. The paper's own mean, 2.117 ms, is also slightly above the abstract's "<= 2 ms".

**Function:** 17 controllers (7 single, 5 dual, 5 garmi) activate and give finite values; 20/20 ordered pairs of the five dual
controllets are accepted. The goals of the example controllers move the joints (e.g. 0.82 rad for the joint impedance example).

### Findings about the code

1. **The dual-arm and garmi simulations control at 500 Hz, not 1 kHz.** `mj_dual.xml:4`, `mj_dual_ng.xml:4` and `garmi*.xml:13`
   set `timestep="0.002"`, and the plugin updates once per step. Measured for the dual arm: 500.0 updates per simulated second.
   The single-arm model uses 0.001. garmi was measured afterwards (follow-up below): 500.0 as well.
2. **A switch blocks the control loop.** `setControllersCallback` holds `control_mtx_` while `start_()` creates the subscription
   and the parameter service (`panda_controller_ros_interface.h:85`), and `update()` waits for that lock. Controllets with
   ROS interfaces hold it for 2.5-5.0 ms on average, the "comless" one for 0.008 ms. Creating both only
   once (`optional_create_ros_interfaces_once.patch`; `stopROSCom()` does not remove them anyway) cuts it to about 0.1 ms.
   On a real robot libfranka runs in its own thread, so the effect there was not measured.
3. The torque limit is one-sided: `std::min(10.0, tau_d[j])` in both dual controllets limits only positive torques
   (`comless_dual_cartesian_impedance_controller.cpp:76`). Is this intended?
4. Parameters differ from Sec. IV: manipulability gain 20 and threshold 1.2 (paper: 10 and 0.1), collision distance 0.23 m
   (paper: 0.05 m).
5. `SetControllers` has an empty reply, so a refused switch is not reported to the caller.
6. `docs/example_scripts/mmc_demo_script.py:145` calls `send_request` without its required `resources` argument (run afterwards, see the follow-up).
7. After Ctrl-C, and after the measurements, the simulator ended with `Node needs to be associated with an executor` in 10 of
   the 13 simulations of the final run. This does not come from our patch (follow-up below).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tenfoldpaper__multipanda_ros2.git
cd tenfoldpaper__multipanda_ros2
docker build -t multipanda_ros2:upstream tools
docker build -t multipanda_ros2:demo -f docker/Dockerfile.demo --build-arg BASE=multipanda_ros2:upstream .
docker run --rm multipanda_ros2:demo
```

About 10 minutes. Add `-v <folder>:/out` (writable for user 1000) to keep the logs and `results.json`; add `switch`, `loop`, `rate` or
`controllers` to run one stage. The optional fix of the switch is applied with `patch -p1` in the workspace source, followed by a rebuild of
`multi_mode_controller` and `multi_mode_controller_impl`.

## Limitations / notes

- Not tested: Fig. 3a (delay to the libfranka thread; needs a robot), Fig. 3c (CPU use; in simulation the process also contains the
  physics), Figs. 4-6 (simulation against the real robot).
- The paper timed the MMC on a real dual-arm set-up with a Ryzen 7735U mini-PC; here it runs inside the simulator, with 3 CPUs of a
  shared computer. Loop times and delays are therefore only indicative.
- Goals: a 4 cm circle published at 1 kHz replaces the paper's circular-field planner.
- The paper does not say between which controllets it switched; the dual and coupled ones were chosen.
- Builds used 2 jobs, runs `--cpus=3`, no GPU. No robot address was contacted. The gripper action and MoveIt were not tested.

## Follow-up (2026-12-23)

Checks made after the runs above, before this branch was proposed. The numbers in the tables are from the earlier runs.

- **garmi rate:** three windows of 10000 updates took 20.0000 simulated seconds each, i.e. 500.0 updates per simulated second at
  real-time factor 1.000. The demo now measures it in the `rate` stage.
- **`headless.patch` changed.** The first version worked without a viewer, but the simulation no longer started *with* the viewer
  (6 of 6 runs, `Service 'robot_description' timed out`), because the viewer waits for the model before the executor runs.
  The new version starts the executor thread before the viewer, as in the authors' answer in issue #10. It starts in both
  modes (3 runs without a viewer, 4 with the viewer under Xvfb). Closing the viewer window by hand was not tested.
- **Abort at the end:** one Ctrl-C to the unpatched simulator with the viewer gives the same abort in 4 of 4 runs.
  `controller_manager` (2.54.4 here) removes its own node from the executor at shutdown, and the destructor in
  `mujoco_ros2_control.cpp` removes it a second time, which throws. With a check there, the simulator ends with an undefined symbol instead:
  `~RobotSim()` is declared in `robot_sim.hpp:19` and defined nowhere. `optional_clean_shutdown.patch` (not applied) changes
  both places. With it the simulator ends cleanly, 4 of 4 runs in each mode.
- **`mmc_demo_script.py`:** as shipped it stops at `import consolemenu`, a package that neither the README nor `tools/Dockerfile`
  mentions. With that package installed, the names of the simulated arms and shorter waits, the first four requests are sent
  (`panda_cartesian_impedance_controller` is not loaded in the dual simulation, so that one is refused) and the fifth stops with
  `TypeError: ... missing 1 required positional argument: 'resources'`.
- **Rebuild and run of this branch**, from a plain clone without `--recursive`: 28 packages built, 23 minutes in total with 2 jobs. The full
  demo took 10 minutes, with 2 CPUs instead of 3 and a load average of 9-24 on 16 threads (busier than before). `rate` and `controllers`
  pass (17 controllers, 20/20 switches), `loop` and `switch` **fail**:

  | Condition | Mean / median (us) | Mean / paper |
  | --- | --- | --- |
  | NF | 35.4 / 21 | 2.08 |
  | CA | 484.7 / 408 | 2.26 |
  | MA | 138.0 / 104 | 1.70 |
  | CA+MA | 537.5 / 434 | 2.15 |
  | C-MA | 124.0 / 98 | 1.48 |

  The switching delay was 4.126 +- 5.417 ms with the 1 ms step and 3.605 +- 2.601 ms with the shipped step. The medians of the loop
  times are those of runs A-C, so the higher means come from a few long cycles (up to 72 ms), most probably caused by the load.

## Reviewer note (2026-12-23)

- Result `partial` confirmed: only the simulation can be tested without a robot, the comparison with the real robot (Figs. 4-6), which is the paper's main result, was not possible, and the final run missed one of the pre-set limits.
- Loop times (15 files of 30000 cycles) and switching delays (12 files of 50 trials) were recomputed from the raw logs and agree with the tables. The paper's bars in Fig. 3b were read again from the page image: about 17, 214, 81, 250 and 84 us.
- Confirmed in the source: `timestep="0.002"` in the dual-arm and garmi models; `std::min(10.0, tau_d[j])` without a lower limit in both dual controllets; the subscription and the service created in `startROSCom()`, called while `control_mtx_` is held exclusively; the empty reply of `SetControllers`; the values 20, 1.2 and 0.23 in `redundancy_resolution.cpp`; the call without `resources` in the demo script.
- The criterion was written at 02:55, before the build. The NF limit (25 us) was missed by the mean in two of three runs, while the medians (18 to 23 us) are below it; on a shared machine without a real-time kernel this says little about the authors' set-up.
