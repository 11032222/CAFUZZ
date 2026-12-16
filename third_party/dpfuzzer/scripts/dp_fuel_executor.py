#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Execute a DPFuzzer scenario with FUEL autonomous exploration."""

import os
import signal
import subprocess
import threading
import time

import numpy as np

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

try:
    from dp_detector import Detector
    from dp_executor import _kill, _wait_exit, make_cloud_msg
except ImportError:  # when imported as a module of the package
    from dpfuzzer.dp_detector import Detector
    from dpfuzzer.dp_executor import _kill, _wait_exit, make_cloud_msg

MAP_TOPIC = "/map_generator/global_cloud"
TRUE_ODOM_TOPIC = "/visual_slam/odom"
PLAN_ODOM_TOPIC = "/state_ukf/odom"
TRIGGER_TOPIC = "/traj_start_trigger"
FINISH_LOG = "finish exploration"


class FuelExecutor(object):
    def __init__(self, scenario, init=(2.0, 5.0, 1.5), timeout=60.0,
                 map_size=(40.0, 24.0, 3.0), box=None, warmup=4.0,
                 log_dir=None):
        self.scenario = scenario
        self.init = tuple(float(v) for v in init)
        self.timeout = float(timeout)
        self.map_size = tuple(float(v) for v in map_size)
        self.box = tuple(float(v) for v in box) if box is not None else self._default_box()
        self.warmup = float(warmup)
        self.log_dir = log_dir or "/tmp/dpfuzzer_fuel"

        self.samples = []
        self.status = None
        self.reason = None
        self.min_distance = float("inf")
        self._finish_seen = threading.Event()
        self._stop_log_reader = threading.Event()

    def _default_box(self):
        pts = []
        for wall in self.scenario.boundaries:
            pts.extend((wall.p1[:2], wall.p2[:2]))
        if not pts:
            raise ValueError("FUEL needs an exploration box for a scenario without boundaries")
        pts = np.asarray(pts, dtype=float)
        xmin, ymin = pts.min(axis=0)
        xmax, ymax = pts.max(axis=0)
        box = (xmin + 0.5, ymin + 0.5, 0.3,
               xmax - 0.5, ymax - 0.5, 2.0)
        if box[0] >= box[3] or box[1] >= box[4]:
            raise ValueError("scenario boundaries are too small for the default exploration box")
        return box

    @staticmethod
    def _free_port():
        import socket
        sock = socket.socket()
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
        sock.close()
        return port

    def _roslaunch_cmd(self, stage):
        cmd = [
            "roslaunch", "dpfuzzer",
            "fuel_sim.launch" if stage == "sim" else "fuel_plan.launch",
            "init_x:=%.3f" % self.init[0],
            "init_y:=%.3f" % self.init[1],
            "init_z:=%.3f" % self.init[2],
            "map_size_x:=%.3f" % self.map_size[0],
            "map_size_y:=%.3f" % self.map_size[1],
            "map_size_z:=%.3f" % self.map_size[2],
        ]
        if stage == "sim":
            cmd.append("odometry_topic:=%s" % PLAN_ODOM_TOPIC)
        else:
            cmd.extend([
                "odom_topic:=%s" % PLAN_ODOM_TOPIC,
                "box_min_x:=%.3f" % self.box[0],
                "box_min_y:=%.3f" % self.box[1],
                "box_min_z:=%.3f" % self.box[2],
                "box_max_x:=%.3f" % self.box[3],
                "box_max_y:=%.3f" % self.box[4],
                "box_max_z:=%.3f" % self.box[5],
            ])
        return cmd

    def _shell_cmd(self, stage):
        scripts = [
            "/opt/ros/noetic/setup.bash",
            os.path.expanduser("~/fuel_ws/devel/setup.bash"),
            os.path.expanduser("~/dpfuzzer_ws/devel/setup.bash --extend"),
        ]
        prefix = " && ".join("source %s" % path for path in scripts
                             if os.path.exists(path.split(" ")[0]))
        command = "unset LD_LIBRARY_PATH; " + prefix + " && exec " + " ".join(self._roslaunch_cmd(stage))
        return ["bash", "-c", command]

    def _watch_planner_log(self, path):
        with open(path, "r", errors="replace") as stream:
            while not self._stop_log_reader.is_set():
                line = stream.readline()
                if not line:
                    time.sleep(0.1)
                    continue
                if FINISH_LOG in line:
                    self._finish_seen.set()
                    return

    @staticmethod
    def _stop_process(proc):
        if proc is None:
            return
        _kill(proc)
        if not _wait_exit(proc, 5.0):
            _kill(proc, signal.SIGKILL)

    def run(self):
        os.makedirs(self.log_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        core_path = os.path.join(self.log_dir, "roscore_%s.log" % stamp)
        sim_path = os.path.join(self.log_dir, "sim_%s.log" % stamp)
        planner_path = os.path.join(self.log_dir, "planner_%s.log" % stamp)
        core_log = open(core_path, "w")
        sim_log = open(sim_path, "w")
        planner_log = open(planner_path, "w")

        self.master_port = self._free_port()
        env = os.environ.copy()
        env["ROS_MASTER_URI"] = "http://localhost:%d" % self.master_port
        os.environ["ROS_MASTER_URI"] = env["ROS_MASTER_URI"]

        roscore = subprocess.Popen(["roscore", "-p", str(self.master_port)],
                                   preexec_fn=os.setsid, env=env,
                                   stdout=core_log, stderr=subprocess.STDOUT)
        sim = None
        planner = None
        log_thread = None
        detector = None
        try:
            import rosgraph
            deadline = time.time() + 15.0
            while not rosgraph.is_master_online(env["ROS_MASTER_URI"]):
                if time.time() > deadline:
                    raise RuntimeError("roscore did not start")
                time.sleep(0.2)

            rospy.init_node("dpfuzzer_fuel_executor", anonymous=True, disable_signals=True)
            cloud_msg = make_cloud_msg(self.scenario.point_cloud())
            cloud_pub = rospy.Publisher(MAP_TOPIC, PointCloud2, queue_size=1, latch=True)
            trigger_pub = rospy.Publisher(TRIGGER_TOPIC, PoseStamped, queue_size=1)
            state = {"t0": None, "pos": None, "vel": None}

            def on_odom(msg):
                p = msg.pose.pose.position
                v = msg.twist.twist.linear
                now = time.time()
                if state["t0"] is None:
                    state["t0"] = now
                state["pos"] = (p.x, p.y, p.z)
                state["vel"] = (v.x, v.y, v.z)
                self.samples.append((now - state["t0"], state["pos"], state["vel"]))

            rospy.Subscriber(TRUE_ODOM_TOPIC, Odometry, on_odom, queue_size=50)

            for _ in range(10):
                cloud_msg.header.stamp = rospy.Time.now()
                cloud_pub.publish(cloud_msg)
                time.sleep(0.1)

            sim = subprocess.Popen(self._shell_cmd("sim"), preexec_fn=os.setsid,
                                   stdout=sim_log, stderr=subprocess.STDOUT, env=env)

            odom_deadline = time.time() + 20.0
            while state["pos"] is None:
                if sim.poll() is not None:
                    self.status, self.reason = "error", "simulator exited"
                    return self._result()
                if time.time() > odom_deadline:
                    self.status, self.reason = "error", "no odometry received"
                    return self._result()
                cloud_msg.header.stamp = rospy.Time.now()
                cloud_pub.publish(cloud_msg)
                time.sleep(0.1)

            warm_end = time.time() + self.warmup
            while time.time() < warm_end:
                if sim.poll() is not None:
                    self.status, self.reason = "error", "simulator exited"
                    return self._result()
                cloud_msg.header.stamp = rospy.Time.now()
                cloud_pub.publish(cloud_msg)
                time.sleep(0.1)

            planner = subprocess.Popen(self._shell_cmd("plan"), preexec_fn=os.setsid,
                                       stdout=planner_log, stderr=subprocess.STDOUT, env=env)
            log_thread = threading.Thread(target=self._watch_planner_log,
                                          args=(planner_path,), daemon=True)
            log_thread.start()

            self.samples = []
            state["t0"] = None
            detector = Detector(self.scenario, None, timeout=self.timeout)
            self.status = None
            start = time.time()
            trigger = PoseStamped()
            trigger.header.frame_id = "world"
            trigger.pose.orientation.w = 1.0
            last_pub = 0.0
            last_trigger = 0.0
            rate = rospy.Rate(30)

            while not rospy.is_shutdown():
                now = time.time()
                if now - last_pub > 1.0:
                    cloud_msg.header.stamp = rospy.Time.now()
                    cloud_pub.publish(cloud_msg)
                    last_pub = now

                # Let exploration_node ingest depth before triggering its FSM.
                if start + 2.0 <= now < start + 4.0 and now - last_trigger > 0.2:
                    trigger.header.stamp = rospy.Time.now()
                    trigger_pub.publish(trigger)
                    last_trigger = now

                if self._finish_seen.is_set():
                    self.status = "reached"
                    self.reason = "exploration finished"
                    break
                if sim.poll() is not None or planner.poll() is not None:
                    self.status = "error"
                    self.reason = "simulator/planner exited"
                    break

                if state["pos"] is not None and self.samples:
                    t = self.samples[-1][0]
                    self.status = detector.update(t, state["pos"], state["vel"])
                    if self.status is not None:
                        break
                elif now - start > 20.0:
                    self.status = "error"
                    self.reason = "no odometry received"
                    break

                if now - start > self.timeout + 30.0:
                    self.status = "error"
                    self.reason = "hard deadline"
                    break
                rate.sleep()

            self.min_distance = detector.min_distance
            return self._result()
        finally:
            self._stop_log_reader.set()
            self._stop_process(planner)
            self._stop_process(sim)
            self._stop_process(roscore)
            if log_thread is not None:
                log_thread.join(timeout=1.0)
            core_log.close()
            sim_log.close()
            planner_log.close()

    def _result(self):
        if not self.samples:
            return {
                "result": self.status or "error",
                "reason": self.reason or "no samples",
                "duration": 0.0,
                "min_distance": self.min_distance,
                "trajectory": np.zeros((0, 10)),
                "init": self.init,
            }
        arr = np.array([(t, p[0], p[1], p[2], v[0], v[1], v[2])
                        for t, p, v in self.samples], dtype=np.float64)
        acc = np.zeros((len(arr), 3))
        if len(arr) > 1:
            dv = np.diff(arr[:, 4:7], axis=0)
            dt = np.diff(arr[:, 0])
            dt[dt <= 1e-6] = 1e-6
            acc[1:] = dv / dt[:, None]
        return {
            "result": self.status or "unknown",
            "reason": self.reason,
            "duration": float(arr[-1, 0]),
            "min_distance": self.min_distance,
            "trajectory": np.hstack([arr, acc]),
            "init": self.init,
        }
