#!/usr/bin/env python3
"""Headless replication demo of multipanda_ros2.

Starts the repository's own MuJoCo launch files without a viewer and measures what the paper states
and a simulation can test: control rate, control loop time (Fig. 3b), controllet switching delay
(Sec. VI-A) and the function of the example controllers. The pass criterion is in CRITERIA below.
"""
import argparse
import json
import math
import os
import pathlib
import re
import signal
import statistics
import subprocess
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from multi_mode_control_msgs.msg import (
    CartesianImpedanceGoal,
    Controller,
    DualCartesianImpedanceGoal,
)
from multi_mode_control_msgs.srv import GetControllers, GetRobotStates, SetControllers
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

HERE = pathlib.Path(__file__).resolve().parent
OUT = pathlib.Path(os.environ.get("OUT_DIR", "."))
HEADLESS = ["headless:=true", "no_render:=true", "unpause:=true"]
SINGLE = ["franka_bringup", "franka_sim.launch.py"]
DUAL = ["franka_bringup", "dual_franka_sim.launch.py"]
DUAL_1KHZ = [str(HERE / "dual_franka_sim_1khz.launch.py")]
GARMI = ["garmi_bringup", "sim_garmi.launch.py"]
BOTH = "mj_left&mj_right"
DC = "dual_cartesian_impedance_controller"
CDC = "des_coupled_dual_cartesian_impedance_controller"
CYCLES = 30000
# condition: controllet, collision avoidance, manipulability, bar of Fig. 3b in microseconds
CONDITIONS = {
    "NF": (DC, 0, 0, 17.0),
    "CA": (DC, 1, 0, 214.0),
    "MA": (DC, 0, 1, 81.0),
    "CA+MA": (DC, 1, 1, 250.0),
    "C-MA": (CDC, 0, 1, 84.0),
}
CRITERIA = {
    "rate_hz": (990.0, 1010.0),
    "realtime_factor": 0.95,
    "loop_factor": 2.0,
    "nf_max_us": 25.0,
    "switch_mean_ms": 2.61,
}
SWITCH_TRIALS = 50


class Client(Node):
    """Service calls and joint state recording."""

    def __init__(self):
        super().__init__("mpanda_demo")
        self.joints = {}
        self.sim_time = 0.0
        self.samples = []
        self.keep = False
        self.create_subscription(JointState, "/joint_states", self.on_joints, 100)
        self.create_subscription(Clock, "/clock", self.on_clock, 10)

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))
        if self.keep:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.samples.append((stamp, self.joints))

    def call(self, srv_type, name, request, timeout=20.0):
        client = self.create_client(srv_type, name)
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service {name} is not available")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        result = future.result()
        self.destroy_client(client)
        if result is None:
            raise RuntimeError(f"no answer from {name}")
        return result

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def record(self, seconds):
        self.samples = []
        self.keep = True
        self.spin_for(seconds)
        self.keep = False
        return self.samples

    def controllers(self):
        reply = self.call(ListControllers, "/controller_manager/list_controllers",
                          ListControllers.Request())
        return {c.name: c.state for c in reply.controller}

    def deactivate(self, names):
        request = SwitchController.Request()
        request.deactivate_controllers = names
        request.strictness = SwitchController.Request.STRICT
        return self.call(SwitchController, "/controller_manager/switch_controller", request).ok

    def set_controllet(self, name, resources):
        request = SetControllers.Request()
        request.controllers = [Controller(name=name, resources=resources)]
        self.call(SetControllers, "/sim_multi_mode_controller/set_controllers", request)

    def active_controllets(self):
        reply = self.call(GetControllers, "/sim_multi_mode_controller/get_controllers",
                          GetControllers.Request())
        return sorted((c.name, r) for c in reply.controllers for r in c.resources)


class Simulation:
    """One run of a launch file; its output goes to OUT/<name>.log."""

    def __init__(self, name, launch, env=None):
        self.log = OUT / f"{name}.log"
        self.stream = self.log.open("w")
        self.process = subprocess.Popen(
            ["ros2", "launch", *launch, *HEADLESS], stdout=self.stream, stderr=subprocess.STDOUT,
            env={**os.environ, **(env or {})}, start_new_session=True)
        rclpy.init()
        self.client = Client()

    def __enter__(self):
        end = time.monotonic() + 120
        while time.monotonic() < end:
            try:
                if self.client.controllers().get("joint_state_broadcaster") == "active":
                    return self
            except RuntimeError as error:
                print(f"[demo] waiting for the simulation: {error}", flush=True)
            self.client.spin_for(0.5)
        self.__exit__()
        raise RuntimeError(f"the simulation did not start, see {self.log}")

    def __exit__(self, *_):
        self.client.destroy_node()
        rclpy.shutdown()
        for sig, wait in ((signal.SIGINT, 15), (signal.SIGKILL, 5)):
            try:
                os.killpg(self.process.pid, sig)
                self.process.wait(wait)
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue
        self.stream.close()

    def spawn(self, controller):
        """Load, configure and activate a controller; True if it is active afterwards."""
        done = subprocess.run(
            ["ros2", "run", "controller_manager", "spawner", controller, "-c",
             "/controller_manager"], stdout=self.stream, stderr=subprocess.STDOUT,
            timeout=90, check=False)
        return done.returncode == 0 and self.client.controllers().get(controller) == "active"

    def lines(self, pattern):
        return re.findall(pattern, self.log.read_text(errors="replace"))

    def wait_lines(self, pattern, count, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and len(self.lines(pattern)) < count:
            if self.process.poll() is not None:
                break
            self.client.spin_for(0.2)
        return self.lines(pattern)


def publish_goals(controllet):
    """Publish desired poses on a small circle at 1 kHz (a stand-in for the paper's planner)."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # SIGTERM simply ends it
    node = rclpy.create_node("goal_publisher")
    coupled = controllet == CDC
    kind = CartesianImpedanceGoal if coupled else DualCartesianImpedanceGoal
    publisher = node.create_publisher(
        kind, f"/mj_left_and_mj_right/{controllet}/desired_pose", 10)
    client = node.create_client(GetRobotStates, "/mj_left_and_mj_right/get_robot_states")
    client.wait_for_service(timeout_sec=30.0)
    future = client.call_async(GetRobotStates.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
    # both arms start in the same posture, each expressed in its own base frame
    state = future.result().states[0]
    posture = state.q
    matrix = state.o_t_ee  # column major
    goal = kind()
    poses = [goal.pose] if coupled else [goal.l_pose, goal.r_pose]
    if coupled:
        goal.q_n = posture
    else:
        goal.l_q_n = posture
        goal.r_q_n = posture
    for pose in poses:  # keep the start orientation (flange down: half a turn about a tilted axis)
        half = 0.5 * math.atan2(matrix[1], matrix[0])
        pose.orientation.w = 0.0
        pose.orientation.x = math.cos(half)
        pose.orientation.y = math.sin(half)
    start = time.monotonic()
    sent = 0
    while rclpy.ok():
        now = time.monotonic() - start
        for pose in poses:
            pose.position.x = matrix[12] + 0.04 * (1 - math.cos(now))
            pose.position.y = matrix[13]
            pose.position.z = matrix[14] + 0.04 * math.sin(now)
        publisher.publish(goal)
        sent += 1
        if sent % 5000 == 0:
            print(f"[goal] {sent / now:.0f} Hz", flush=True)
        time.sleep(max(0.0, sent * 1e-3 - (time.monotonic() - start)))


def load_average():
    return round(os.getloadavg()[0], 1)


def stage_rate(results):
    for name, launch, controller in (
            ("single", SINGLE, "multi_mode_controller"),
            ("dual_shipped", DUAL, "sim_multi_mode_controller"),
            ("dual_1khz", DUAL_1KHZ, "sim_multi_mode_controller"),
            ("garmi_shipped", GARMI, "sim_multi_mode_controller")):
        with Simulation(f"rate_{name}", launch) as sim:
            if name == "single":
                sim.client.spin_for(5)  # the launch file starts the Cartesian controller itself
                if sim.client.controllers().get("cartesian_impedance_controller") == "active":
                    sim.client.deactivate(["cartesian_impedance_controller"])
            active = sim.spawn(controller)
            pattern = r"\[measure\] rate cycles=(\d+) sim_s=([\d.]+) wall_s=([\d.]+)"
            rows = [tuple(map(float, r)) for r in sim.wait_lines(pattern, 3, 120)]
        cycles, sim_s, wall_s = (sum(column) for column in zip(*rows)) if rows else (0, 1, 1)
        results[f"rate_{name}"] = {
            "active": active, "cycles": cycles, "hz_sim": cycles / sim_s,
            "hz_wall": cycles / wall_s, "realtime_factor": sim_s / wall_s, "load": load_average()}
        print(f"[demo] rate {name}: {cycles / sim_s:.1f} updates per simulated second, "
              f"real-time factor {sim_s / wall_s:.3f} (load {load_average()})", flush=True)
    single = results["rate_single"]
    low, high = CRITERIA["rate_hz"]
    return low <= single["hz_sim"] <= high and (
        single["realtime_factor"] >= CRITERIA["realtime_factor"])


def stage_loop(results):
    table = {}
    for name, (controllet, collision, manipulability, paper) in CONDITIONS.items():
        times = OUT / f"loop_{name}"
        env = {"MPANDA_CA": str(collision), "MPANDA_MA": str(manipulability),
               "MPANDA_LOG_CONTROLLET": controllet, "MPANDA_LOG_FILE": str(times)}
        with Simulation(f"loop_{name}_sim", DUAL_1KHZ, env) as sim:
            sim.spawn("sim_multi_mode_controller")
            if controllet != DC:
                sim.client.set_controllet(controllet, [BOTH])
            with (OUT / f"loop_{name}_goals.log").open("w") as stream:
                goals = subprocess.Popen(
                    [sys.executable, __file__, "--publish", controllet], stdout=stream)
                _, span = motion(sim.client.record(8.0), "mj_left_joint")
                sim.wait_lines(r"\[measure\] loop times written", 1, 150)
                goals.terminate()
                goals.wait()
        # the authors' writer appends _time.txt and stores seconds with 1 us resolution
        file = pathlib.Path(f"{times}_time.txt")
        data = [float(v) * 1e6 for v in file.read_text().split()] if file.exists() else []
        if not data:
            print(f"[demo] loop {name}: no data", flush=True)
            results["loop"] = table
            return False
        data.sort()
        table[name] = {
            "n": len(data), "mean_us": statistics.fmean(data), "sd_us": statistics.pstdev(data),
            "median_us": data[len(data) // 2], "p99_us": data[int(len(data) * 0.99)],
            "max_us": data[-1], "over_1ms": sum(v > 1000 for v in data), "paper_us": paper,
            "joint_motion_rad": span, "load": load_average(),
            "goals_discarded": len(sim.lines(r"Discarding target pose"))}
        row = table[name]
        print(f"[demo] loop {name}: mean {row['mean_us']:.1f} us, sd {row['sd_us']:.1f}, median "
              f"{row['median_us']:.0f}, p99 {row['p99_us']:.0f}, max {row['max_us']:.0f}, over 1 ms "
              f"{row['over_1ms']}/{row['n']} (paper {paper:.0f}; load {row['load']}; arm moved "
              f"{span:.2f} rad, discarded-goal warnings {row['goals_discarded']})", flush=True)
    results["loop"] = table
    mean = {name: row["mean_us"] for name, row in table.items()}
    factor = CRITERIA["loop_factor"]
    return (mean["NF"] < mean["MA"] < mean["CA"] < mean["CA+MA"]
            and mean["NF"] < CRITERIA["nf_max_us"] and max(mean.values()) < 1000
            and all(1 / factor <= row["mean_us"] / row["paper_us"] <= factor
                    for row in table.values()))


def stage_switch(results):
    ok = False
    for name, launch in (("dual_1khz", DUAL_1KHZ), ("dual_shipped", DUAL)):
        with Simulation(f"switch_{name}", launch) as sim:
            sim.spawn("sim_multi_mode_controller")
            pattern = r"\[measure\] switch delay_ms=([\d.]+) cycles=(\d+)"
            sim.client.spin_for(2)
            for trial in range(SWITCH_TRIALS):
                sim.client.set_controllet(CDC if trial % 2 == 0 else DC, [BOTH])
                sim.client.spin_for(0.3 + 0.0137 * (trial % 7))
            rows = sim.wait_lines(pattern, SWITCH_TRIALS, 10)
            held = [float(h) for h in sim.lines(r"\[measure\] switch parts .* held_ms=([\d.]+)")]
        delays = [float(d) for d, _ in rows]
        cycles = [int(c) for _, c in rows]
        if len(delays) < 2:
            print(f"[demo] switch {name}: no data", flush=True)
            return False
        row = {"n": len(delays), "mean_ms": statistics.fmean(delays),
               "sd_ms": statistics.stdev(delays), "min_ms": min(delays), "max_ms": max(delays),
               "mean_cycles": statistics.fmean(cycles), "delays_ms": delays, "cycles": cycles,
               "held_ms": held, "load": load_average()}
        results[f"switch_{name}"] = row
        print(f"[demo] switch {name}: {row['n']} trials, mean {row['mean_ms']:.3f} ms, sd "
              f"{row['sd_ms']:.3f}, min {row['min_ms']:.3f}, max {row['max_ms']:.3f}, "
              f"{row['mean_cycles']:.2f} control cycles (paper 2.117 +- 0.493 ms); "
              f"control loop locked out for {statistics.fmean(held):.3f} ms of it ("
              f"load {row['load']})", flush=True)
        if name == "dual_1khz":
            ok = len(delays) == SWITCH_TRIALS and row["mean_ms"] <= CRITERIA["switch_mean_ms"]
    return ok


def motion(samples, prefix=""):
    """Largest excursion of any joint, and whether all values are finite."""
    names = [n for n in samples[0][1] if prefix in n] if samples else []
    spans = {n: max(s[1].get(n, math.nan) for s in samples)
             - min(s[1].get(n, math.nan) for s in samples) for n in names}
    finite = bool(spans) and all(math.isfinite(v) for v in spans.values())
    return finite, max(spans.values(), default=math.nan)


def try_controllers(sim, label, names, results, exclusive):
    """Activate the controllers one after the other and record 6 s of motion for each."""
    ok = True
    for name in names:
        active = sim.spawn(name)
        finite, span = motion(sim.client.record(6.0))
        alive = sim.process.poll() is None and not sim.lines(r"mujoco_node-\d+\]: process has died")
        results[f"{label}/{name}"] = {"active": active, "finite": finite, "max_span_rad": span,
                                      "alive": alive}
        print(f"[demo] {label} {name}: active={active} finite={finite} largest joint motion "
              f"{span:.4f} rad, simulator alive={alive}", flush=True)
        ok &= active and finite and alive
        if active and name in exclusive:
            sim.client.deactivate([name])
    return ok


def stage_controllers(results):
    table = results.setdefault("controllers", {})
    effort = ["joint_impedance_example_controller", "cartesian_impedance_example_controller",
              "joint_impedance_controller", "multi_mode_controller"]
    with Simulation("controllers_single", SINGLE) as sim:
        sim.client.spin_for(5)
        started = sim.client.controllers().get("cartesian_impedance_controller") == "active"
        table["single/cartesian_impedance_controller"] = {"active": started}
        print(f"[demo] single cartesian_impedance_controller: active={started}", flush=True)
        if started:
            sim.client.deactivate(["cartesian_impedance_controller"])
        ok = started & try_controllers(
            sim, "single",
            ["franka_robot_state_broadcaster", "franka_robot_model_broadcaster", *effort],
            table, effort)
    effort = ["dual_joint_impedance_example_controller", "dual_joint_velocity_example_controller"]
    with Simulation("controllers_dual", DUAL) as sim:
        ok &= try_controllers(
            sim, "dual", ["franka_left_robot_state_broadcaster",
                          "franka_right_robot_state_broadcaster", *effort,
                          "sim_multi_mode_controller"], table, effort)
        ok &= switch_matrix(sim, "dual", "mj_left", "mj_right", table)
    with Simulation("controllers_garmi", GARMI) as sim:
        effort = ["left_joint_impedance_example_controller",
                  "right_joint_impedance_example_controller"]
        ok &= try_controllers(
            sim, "garmi", ["garmi_base_controller", "garmi_head_controller", *effort,
                           "sim_multi_mode_controller"], table, effort)
    return ok


def switch_matrix(sim, label, left, right, table):
    """Every ordered pair of the five controllets; the service reply is empty, so read back."""
    both = [f"{left}&{right}"]
    single = [left, right]
    controllets = {
        "comless_coupled_dual_cartesian_impedance_controller": both, DC: both, CDC: both,
        "panda_joint_impedance_controller": single, "panda_joint_velocity_controller": single}
    good = 0
    pairs = [(a, b) for a in controllets for b in controllets if a != b]
    for first, second in pairs:
        for name in (first, second):
            sim.client.set_controllet(name, controllets[name])
        expected = sorted((second, r) for r in controllets[second])
        good += sim.client.active_controllets() == expected
        sim.client.spin_for(0.1)
    finite, span = motion(sim.client.record(3.0))
    table[f"{label}/switch_matrix"] = {"accepted": good, "pairs": len(pairs), "finite": finite}
    print(f"[demo] {label} controllet switches accepted: {good}/{len(pairs)}, finite={finite}, "
          f"joint motion afterwards {span:.4f} rad", flush=True)
    return good == len(pairs) and finite


STAGES = {"rate": stage_rate, "loop": stage_loop, "switch": stage_switch,
          "controllers": stage_controllers}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stages", nargs="*", default=["all"])
    parser.add_argument("--publish", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.publish:
        publish_goals(args.publish)
        return 0
    stages = list(STAGES) if "all" in args.stages else args.stages
    results, verdict = {}, {}
    for stage in stages:
        try:
            verdict[stage] = bool(STAGES[stage](results))
        except (RuntimeError, subprocess.TimeoutExpired) as error:
            print(f"[demo] {stage}: {error}", flush=True)
            verdict[stage] = False
        print(f"[demo] criterion {stage}: {'PASS' if verdict[stage] else 'FAIL'}", flush=True)
        (OUT / "results.json").write_text(json.dumps({**results, "verdict": verdict}, indent=1))
    passed = all(verdict.values())
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'} {verdict}", flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
