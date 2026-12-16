#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Ego-Planner-Swarm executor: several drones share one injected point cloud.

Differences with the single-drone case (see ``run_in_sim.launch`` of
ego-planner-swarm):

  * every drone has its own ``drone_<id>_`` namespace and odometry topic
    ``/drone_<id>_visual_slam/odom``;
  * the goal is read from ``point0_*`` by the planner itself (the waypoint
    generator is commented out upstream), ``flight_type`` is 2;
  * all ``pcl_render_node`` instances subscribe to the same
    ``/map_generator/global_cloud``, so one cloud serves the whole swarm;
  * the simulated drone is ``poscmd_2_odom`` (kinematic), not the so3 dynamics.

The launch files are generated on the fly because roslaunch cannot loop over a
variable number of drones.  As for the single drone, the simulators are started
first and the planners only after the grid maps are filled (``warmup``).
"""

import math
import os
import os.path as osp
import signal
import subprocess
import time

import numpy as np

from dp_detector import (COLLISION, IMMOBILITY, REACHED, TIMEOUT_KIND, Detector)
from dp_executor import _kill, _wait_exit

ODOM_TOPIC = "visual_slam/odom"
CLOUD_TOPIC = "/map_generator/global_cloud"


def _sim_xml(formation, map_size):
    out = ["<launch>"]
    for i, drone in enumerate(formation):
        out.append('  <include file="$(find ego_planner)/launch/simulator.xml">')
        out.append('    <arg name="drone_id" value="%d"/>' % i)
        for k, v in zip("xyz", map_size):
            out.append('    <arg name="map_size_%s_" value="%.1f"/>' % (k, v))
        for k, v in zip("xyz", drone["init"]):
            out.append('    <arg name="init_%s_" value="%.3f"/>' % (k, v))
        out.append('    <arg name="odometry_topic" value="%s"/>' % ODOM_TOPIC)
        out.append('    <arg name="c_num" value="0"/>')
        out.append('    <arg name="p_num" value="0"/>')
        out.append('    <arg name="min_dist" value="0.5"/>')
        out.append("  </include>")
    out.append("</launch>")
    return "\n".join(out)


def _plan_xml(formation, map_size):
    out = ["<launch>"]
    for i, drone in enumerate(formation):
        out.append('  <include file="$(find ego_planner)/launch/advanced_param.xml">')
        out.append('    <arg name="drone_id" value="%d"/>' % i)
        for k, v in zip("xyz", map_size):
            out.append('    <arg name="map_size_%s_" value="%.1f"/>' % (k, v))
        out.append('    <arg name="odometry_topic" value="%s"/>' % ODOM_TOPIC)
        out.append('    <arg name="obj_num_set" value="1"/>')
        out.append('    <arg name="camera_pose_topic" value="pcl_render_node/camera_pose"/>')
        out.append('    <arg name="depth_topic" value="pcl_render_node/depth"/>')
        out.append('    <arg name="cloud_topic" value="pcl_render_node/cloud"/>')
        for name, val in (("cx", 321.04638671875), ("cy", 243.44969177246094),
                          ("fx", 387.229248046875), ("fy", 387.229248046875)):
            out.append('    <arg name="%s" value="%.10f"/>' % (name, val))
        out.append('    <arg name="max_vel" value="2.0"/>')
        out.append('    <arg name="max_acc" value="3.0"/>')
        out.append('    <arg name="planning_horizon" value="7.5"/>')
        out.append('    <arg name="use_distinctive_trajs" value="true"/>')
        out.append('    <arg name="flight_type" value="2"/>')
        out.append('    <arg name="point_num" value="1"/>')
        for k, v in zip("xyz", drone["goal"]):
            out.append('    <arg name="point0_%s" value="%.3f"/>' % (k, v))
        for j in range(1, 5):
            for k in "xyz":
                out.append('    <arg name="point%d_%s" value="0.0"/>' % (j, k))
        out.append("  </include>")
        out.append('  <node pkg="ego_planner" name="drone_%d_traj_server" '
                   'type="traj_server" output="screen">' % i)
        out.append('    <remap from="position_cmd" to="drone_%d_planning/pos_cmd"/>' % i)
        out.append('    <remap from="~planning/bspline" to="drone_%d_planning/bspline"/>' % i)
        out.append('    <param name="traj_server/time_forward" value="1.0" type="double"/>')
        out.append("  </node>")
    out.append("</launch>")
    return "\n".join(out)


class SwarmExecutor(object):
    def __init__(self, scenario, formation, timeout=25.0, map_size=(40.0, 24.0, 3.0),
                 clearance=0.30, warmup=4.0, log_dir=None, workspace="~/ego-planner-swarm"):
        self.scenario = scenario
        self.formation = formation
        self.timeout = timeout
        self.map_size = tuple(map_size)
        self.clearance = clearance
        self.warmup = warmup
        self.workspace = os.path.expanduser(workspace)
        self.log_dir = log_dir or "/tmp/dpfuzzer_swarm"

        self.n = len(formation)
        self.pos = [None] * self.n
        self.vel = [None] * self.n
        self.samples = [[] for _ in range(self.n)]
        self.status = None
        self.reason = None
        self.min_distance = float("inf")
        self.min_swarm_distance = float("inf")
        self.drone_status = [None] * self.n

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

    def _shell_cmd(self, launch_path):
        scripts = ["/opt/ros/noetic/setup.bash",
                   osp.join(self.workspace, "devel/setup.bash"),
                   os.path.expanduser("~/dpfuzzer_ws/devel/setup.bash --extend")]
        prefix = " && ".join("source %s" % s for s in scripts if os.path.exists(s.split(" ")[0]))
        return ["bash", "-c", prefix + " && exec roslaunch " + launch_path]

    @staticmethod
    def _free_port():
        import socket
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        return port

    # ------------------------------------------------------------------- run
    def run(self):
        import rospy
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header

        os.makedirs(self.log_dir, exist_ok=True)
        port = self._free_port()
        os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % port
        os.environ["ROS_IP"] = "127.0.0.1"
        stamp = str(int(time.time()))
        core_log = open(osp.join(self.log_dir, "roscore_%s.log" % stamp), "w")
        sim_log = open(osp.join(self.log_dir, "sim_%s.log" % stamp), "w")
        plan_log = open(osp.join(self.log_dir, "planner_%s.log" % stamp), "w")
        sim_path = osp.join(self.log_dir, "swarm_sim_%s.launch" % stamp)
        plan_path = osp.join(self.log_dir, "swarm_plan_%s.launch" % stamp)
        with open(sim_path, "w") as f:
            f.write(_sim_xml(self.formation, self.map_size))
        with open(plan_path, "w") as f:
            f.write(_plan_xml(self.formation, self.map_size))

        roscore = subprocess.Popen(["roscore", "-p", str(port)], preexec_fn=os.setsid,
                                   stdout=core_log, stderr=subprocess.STDOUT, env=self._env())
        sim = planner = None
        t0 = [None]

        try:
            rospy.init_node("dp_swarm_executor", anonymous=True)
            pub = rospy.Publisher(CLOUD_TOPIC, PointCloud2, queue_size=1, latch=True)

            state = {"t0": None}

            def make_cb(i):
                def cb(msg):
                    p = msg.pose.pose.position
                    v = msg.twist.twist.linear
                    self.pos[i] = np.array([p.x, p.y, p.z])
                    self.vel[i] = np.array([v.x, v.y, v.z])
                    if state["t0"] is not None:
                        t = time.time() - state["t0"]
                        acc = np.zeros(3)
                        if self.samples[i]:
                            dt = t - self.samples[i][-1][0]
                            if dt > 1e-3:
                                acc = (self.vel[i] - self.samples[i][-1][4:7]) / dt
                        self.samples[i].append(np.concatenate(
                            ([t], self.pos[i], self.vel[i], acc)))
                return cb

            subs = [rospy.Subscriber("/drone_%d_%s" % (i, ODOM_TOPIC), Odometry,
                                     make_cb(i), queue_size=50)
                    for i in range(self.n)]

            cloud = point_cloud2.create_cloud_xyz32(
                Header(frame_id="world"),
                np.asarray(self.scenario.point_cloud(), dtype=np.float32).tolist())
            for _ in range(10):
                cloud.header.stamp = rospy.Time.now()
                pub.publish(cloud)
                time.sleep(0.1)

            sim = subprocess.Popen(self._shell_cmd(sim_path), preexec_fn=os.setsid,
                                   stdout=sim_log, stderr=subprocess.STDOUT, env=self._env())

            deadline = time.time() + 25.0
            while any(p is None for p in self.pos):
                if sim.poll() is not None or time.time() > deadline:
                    self.status, self.reason = "error", "no swarm odometry"
                    return self._result()
                cloud.header.stamp = rospy.Time.now()
                pub.publish(cloud)
                time.sleep(0.1)

            warm_end = time.time() + self.warmup
            while time.time() < warm_end:
                cloud.header.stamp = rospy.Time.now()
                pub.publish(cloud)
                time.sleep(0.1)

            planner = subprocess.Popen(self._shell_cmd(plan_path), preexec_fn=os.setsid,
                                       stdout=plan_log, stderr=subprocess.STDOUT, env=self._env())
            state["t0"] = time.time()
            self.samples = [[] for _ in range(self.n)]

            detectors = [Detector(self.scenario, d["goal"], timeout=1e9)
                         for d in self.formation]
            start = time.time()
            last_pub = 0.0
            rate = rospy.Rate(30)
            while not rospy.is_shutdown():
                now = time.time()
                if now - last_pub > 1.0:
                    cloud.header.stamp = rospy.Time.now()
                    pub.publish(cloud)
                    last_pub = now
                if sim.poll() is not None or planner.poll() is not None:
                    self.status, self.reason = "error", "simulator/planner exited"
                    break
                if any(p is None for p in self.pos) or not self.samples[0]:
                    rate.sleep()
                    continue

                t = now - start
                reached = 0
                for i in range(self.n):
                    if self.drone_status[i] == REACHED:
                        reached += 1
                        continue        # a landed drone must not look "immobile"
                    kind = detectors[i].update(t, self.pos[i], self.vel[i])
                    if kind in (COLLISION, IMMOBILITY):
                        self.status = kind
                        self.reason = "drone %d" % i
                        break
                    if kind == REACHED:
                        self.drone_status[i] = REACHED
                    if self.drone_status[i] == REACHED:
                        reached += 1
                self.min_distance = min(self.min_distance,
                                        min(d.min_distance for d in detectors))
                if self.status:
                    break

                for i in range(self.n):
                    for j in range(i + 1, self.n):
                        d = float(np.linalg.norm(self.pos[i] - self.pos[j]))
                        self.min_swarm_distance = min(self.min_swarm_distance, d)
                        if d < self.clearance:
                            self.status = COLLISION
                            self.reason = "drone %d and %d too close (%.2f m)" % (i, j, d)
                            break
                    if self.status:
                        break
                if self.status:
                    break
                if reached == self.n:
                    self.status, self.reason = REACHED, "all drones reached"
                    break
                if t > self.timeout:
                    self.status, self.reason = TIMEOUT_KIND, "not all drones reached"
                    break
                rate.sleep()
        finally:
            for proc in (planner, sim):
                if proc is not None:
                    _kill(proc)
                    if not _wait_exit(proc, 5.0):
                        _kill(proc, signal.SIGKILL)
            _kill(roscore)
            if not _wait_exit(roscore, 5.0):
                _kill(roscore, signal.SIGKILL)
            core_log.close()
            sim_log.close()
            plan_log.close()
        return self._result()

    def _result(self):
        trajs = [np.asarray(s) if s else np.zeros((0, 10)) for s in self.samples]
        flat = np.vstack([t for t in trajs if len(t)]) if any(len(t) for t in trajs) \
            else np.zeros((0, 10))
        return {
            "result": self.status or "error",
            "reason": self.reason,
            "duration": float(flat[-1][0]) if len(flat) else 0.0,
            "min_distance": float(self.min_distance),
            "min_swarm_distance": float(self.min_swarm_distance),
            "trajectory": flat,
            "trajectories": trajs,
            "drones": [{"init": list(d["init"]), "goal": list(d["goal"]),
                        "status": self.drone_status[i]} for i, d in enumerate(self.formation)],
        }
