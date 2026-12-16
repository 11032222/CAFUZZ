#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Scenario executor of DPFuzzer (Section III-C).

For one scenario it

  1. starts a private roscore,
  2. publishes the scenario point cloud on ``map_generator/global_cloud`` so the
     simulated depth camera (pcl_render_node) renders it,
  3. launches ego-planner in the so3 quadrotor simulator,
  4. records the drone status ds = <P, V, A> at every odometry sample,
  5. stops on the first misbehavior reported by :mod:`dp_detector`.

The launch file keeps the parameters used by DPFuzzer: 120 deg HFOV depth
camera with 4 m sensing range, max_vel 1.6, max_acc 2.6, obstacle inflation
0.299 and lambda_collision 1.0.
"""

import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField

try:
    from dp_detector import Detector
    from dp_scenario import Scenario
except ImportError:  # when imported as a module of the package
    from dpfuzzer.dp_detector import Detector
    from dpfuzzer.dp_scenario import Scenario

MAP_TOPIC = "map_generator/global_cloud"
ODOM_TOPIC = "visual_slam/odom0"


def make_cloud_msg(points, frame_id="world"):
    pts = np.asarray(points, dtype=np.float32)
    msg = PointCloud2()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(pts)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.point_step * len(pts)
    msg.is_dense = True
    msg.data = pts.tobytes()
    return msg


def _kill(proc, sig=signal.SIGINT):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), sig)
    except OSError:
        return


def _wait_exit(proc, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if proc.poll() is not None:
            return True
        time.sleep(0.1)
    return False


class EgoPlannerExecutor(object):
    def __init__(self, scenario, goal=(6.5, -5.0, 1.5), init=(2.0, 5.0, 1.5),
                 timeout=25.0, map_size=(40.0, 24.0, 2.0), launch_pkg="dpfuzzer",
                 launch_file="run_in_sim.launch", odom_topic=ODOM_TOPIC,
                 log_dir=None, extra_args=None, warmup=4.0):
        self.scenario = scenario
        self.goal = tuple(goal)
        self.init = tuple(init)
        self.timeout = timeout
        self.map_size = tuple(map_size)
        self.launch_pkg = launch_pkg
        self.launch_file = launch_file
        self.odom_topic = odom_topic
        self.log_dir = log_dir or "/tmp/dpfuzzer"
        self.extra_args = list(extra_args or [])
        self.warmup = warmup

        self.samples = []          # [(t, p, v)]
        self.status = None
        self.reason = None
        self.min_distance = float("inf")

    # ------------------------------------------------------------------ utils
    def _env(self):
        env = os.environ.copy()
        ros_home = env.get("ROS_HOME", "/tmp/dpfuzzer_ros_home")
        try:
            os.makedirs(ros_home, exist_ok=True)
        except OSError:
            pass
        env["ROS_HOME"] = ros_home
        return env

    @staticmethod
    def _free_port():
        import socket
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        return port

    def _roslaunch_cmd(self, stage="sim"):
        common = [
            "map_size_x:=%.1f" % self.map_size[0],
            "map_size_y:=%.1f" % self.map_size[1],
            "map_size_z:=%.1f" % self.map_size[2],
            "odom_topic:=%s" % self.odom_topic,
        ]
        if stage == "sim":
            cmd = ["roslaunch", self.launch_pkg, "sim.launch",
                   "init_x:=%.3f" % self.init[0],
                   "init_y:=%.3f" % self.init[1],
                   "init_z:=%.3f" % self.init[2]]
        else:
            cmd = ["roslaunch", self.launch_pkg, "planner.launch",
                   "gx:=%.3f" % self.goal[0],
                   "gy:=%.3f" % self.goal[1],
                   "gz:=%.3f" % self.goal[2]]
        return cmd + common + self.extra_args

    def _shell_cmd(self, stage="sim"):
        """A catkin workspace must be sourced with ``--extend`` to stack them."""
        scripts = [
            "/opt/ros/noetic/setup.bash",
            os.path.expanduser("~/ego-planner/devel/setup.bash"),
            os.path.expanduser("~/dpfuzzer_ws/devel/setup.bash --extend"),
        ]
        prefix = " && ".join("source %s" % s for s in scripts if os.path.exists(s.split(" ")[0]))
        return ["bash", "-c", prefix + " && exec " + " ".join(self._roslaunch_cmd(stage))]

    # -------------------------------------------------------------------- run
    def run(self):
        os.makedirs(self.log_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        core_log = open(os.path.join(self.log_dir, "roscore_%s.log" % stamp), "w")
        sim_log = open(os.path.join(self.log_dir, "sim_%s.log" % stamp), "w")
        planner_log = open(os.path.join(self.log_dir, "planner_%s.log" % stamp), "w")

        self.master_port = self._free_port()
        env = self._env()
        env["ROS_MASTER_URI"] = "http://localhost:%d" % self.master_port
        os.environ["ROS_MASTER_URI"] = env["ROS_MASTER_URI"]

        roscore = subprocess.Popen(["roscore", "-p", str(self.master_port)],
                                   preexec_fn=os.setsid, env=env,
                                   stdout=core_log, stderr=subprocess.STDOUT)
        sim = None
        planner = None
        try:
            import rosgraph
            deadline = time.time() + 15.0
            while not rosgraph.is_master_online(env["ROS_MASTER_URI"]):
                if time.time() > deadline:
                    raise RuntimeError("roscore did not start")
                time.sleep(0.2)

            rospy.init_node("dpfuzzer_executor", anonymous=True, disable_signals=True)
            cloud = self.scenario.point_cloud()
            pub = rospy.Publisher(MAP_TOPIC, PointCloud2, queue_size=1)
            cloud_msg = make_cloud_msg(cloud)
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

            rospy.Subscriber(self.odom_topic, Odometry, on_odom, queue_size=50)

            # the map must exist before the depth camera renders the first frame
            for _ in range(10):
                cloud_msg.header.stamp = rospy.Time.now()
                pub.publish(cloud_msg)
                time.sleep(0.1)

            sim = subprocess.Popen(self._shell_cmd("sim"), preexec_fn=os.setsid,
                                   stdout=sim_log, stderr=subprocess.STDOUT,
                                   env=self._env())
            planner = None

            # wait for the drone, then let the depth camera fill the grid map
            odom_deadline = time.time() + 20.0
            while state["pos"] is None:
                if sim.poll() is not None:
                    self.status, self.reason = "error", "simulator exited"
                    return self._result()
                if time.time() > odom_deadline:
                    self.status, self.reason = "error", "no odometry received"
                    return self._result()
                cloud_msg.header.stamp = rospy.Time.now()
                pub.publish(cloud_msg)
                time.sleep(0.1)
            warm_end = time.time() + self.warmup
            while time.time() < warm_end:
                if sim.poll() is not None:
                    self.status, self.reason = "error", "simulator exited"
                    return self._result()
                cloud_msg.header.stamp = rospy.Time.now()
                pub.publish(cloud_msg)
                time.sleep(0.1)

            # the planner takes off only after the scenario is already mapped
            planner = subprocess.Popen(self._shell_cmd("planner"), preexec_fn=os.setsid,
                                       stdout=planner_log, stderr=subprocess.STDOUT,
                                       env=self._env())
            self.samples = []
            state["t0"] = None

            detector = Detector(self.scenario, self.goal, timeout=self.timeout)
            self.status = None
            start = time.time()
            last_pub = 0.0
            rate = rospy.Rate(30)
            while not rospy.is_shutdown():
                now = time.time()
                if now - last_pub > 1.0:
                    cloud_msg.header.stamp = rospy.Time.now()
                    pub.publish(cloud_msg)
                    last_pub = now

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
            result = self._result()
            return result
        finally:
            if planner is not None:
                _kill(planner)
                if not _wait_exit(planner, 5.0):
                    _kill(planner, signal.SIGKILL)
            if sim is not None:
                _kill(sim)
                if not _wait_exit(sim, 5.0):
                    _kill(sim, signal.SIGKILL)
            _kill(roscore)
            if not _wait_exit(roscore, 5.0):
                _kill(roscore, signal.SIGKILL)
            core_log.close()
            sim_log.close()
            planner_log.close()

    # ----------------------------------------------------------------- result
    def _result(self):
        if not self.samples:
            return {
                "result": self.status or "error",
                "reason": self.reason or "no samples",
                "duration": 0.0,
                "min_distance": self.min_distance,
                "trajectory": np.zeros((0, 7)),
                "goal": self.goal,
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
            "trajectory": np.hstack([arr, acc]),   # t, p, v, a
            "goal": self.goal,
            "init": self.init,
        }
