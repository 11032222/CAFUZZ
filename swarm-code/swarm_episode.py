#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""EGO-Swarm 3 机单 episode 桥接（子进程入口）。

与单机 ego_episode.py 的差异：
  * 点云仍然只有一张全局 /map_generator/global_cloud，三架各自 pcl_render_node
    订阅它，因此每架无人机通过自己的 5 m 深度相机发现墙、各自维护 GridMap；
  * 每架 odom 为 /drone_<i>_visual_slam/odom；
  * 静态障碍碰撞阈值 0.15 m（与单机一致），机间碰撞阈值 0.30 m（DPFuzzer
    SwarmExecutor 的默认 clearance，见 dp_swarm_executor.py）；
  * 任意一架失败立即结束；到达的无人机原地悬停并继续参与机间距离检查，
    直到所有无人机到达。

用法（需先 source ROS / ego-planner-swarm 环境）：
  python3 swarm_episode.py --walls walls.json --formation formation.json --out /tmp/ep
"""
import argparse
import json
import math
import os
import os.path as osp
import signal
import socket
import subprocess
import sys
import time

import numpy as np

RES = 0.1
Z0, Z1 = -0.2, 3.0
ODOM_TOPIC = "visual_slam/odom"
CLOUD_TOPIC = "/map_generator/global_cloud"

COLLISION_THRESHOLD = 0.15
IMMOBILITY_TIME = 10.0
IMMOBILITY_SPEED = 0.10
ARRIVE_DIST = 0.40
ARRIVE_SPEED = 0.30


# ------------------------------------------------------------------ scenario
def wall_points(w, res=RES):
    """把 OBB 插入墙采样成竖直薄板点云（与单机 ego_episode.py 相同）。"""
    cx, cy = float(w["cx"]), float(w["cy"])
    ang = float(w["angle"])
    hl, ht = float(w["hl"]), float(w["ht"])
    c, s = math.cos(ang), math.sin(ang)
    corners = [(-hl, -ht), (hl, -ht), (hl, ht), (-hl, ht)]
    xy = []
    for k in range(4):
        u0, v0 = corners[k]
        u1, v1 = corners[(k + 1) % 4]
        n = max(2, int(math.hypot(u1 - u0, v1 - v0) / res) + 1)
        for i in range(n):
            t = i / float(n - 1)
            u = u0 + (u1 - u0) * t
            v = v0 + (v1 - v0) * t
            xy.append((cx + u * c - v * s, cy + u * s + v * c))
    xy = np.unique(np.round(np.asarray(xy, dtype=np.float64), 6), axis=0)

    zs = np.arange(Z0, Z1 + 1e-9, res)
    out = np.empty((len(xy) * len(zs), 3), dtype=np.float64)
    for i, z in enumerate(zs):
        out[i * len(xy):(i + 1) * len(xy), :2] = xy
        out[i * len(xy):(i + 1) * len(xy), 2] = z
    return out


def obb_distance(w, p, c=None, s=None):
    cx, cy = float(w["cx"]), float(w["cy"])
    hl, ht = float(w["hl"]), float(w["ht"])
    c = math.cos(float(w["angle"])) if c is None else c
    s = math.sin(float(w["angle"])) if s is None else s
    dx, dy = p[0] - cx, p[1] - cy
    u = dx * c + dy * s
    v = -dx * s + dy * c
    qu = abs(u) - hl
    qv = abs(v) - ht
    if qu <= 0.0 and qv <= 0.0:
        d = max(qu, qv)
    else:
        d = math.hypot(max(qu, 0.0), max(qv, 0.0))
    z = p[2]
    if z < Z0:
        dz = Z0 - z
    elif z > Z1:
        dz = z - Z1
    else:
        dz = 0.0
    return math.hypot(max(d, 0.0), dz) if d > 0.0 else d


class CloudScenario(object):
    """全局点云（基础点云 + 所有 OBB 墙）；三机共享同一张场景。"""

    def __init__(self, cloud, walls=()):
        cloud = np.asarray(cloud, dtype=np.float32).reshape(-1, 3)
        self.cloud = cloud
        self.walls = []
        for w in walls:
            self.walls.append({k: float(w[k]) for k in ("cx", "cy", "angle", "hl", "ht")})
        chunks = [cloud.astype(np.float64)]
        for w in self.walls:
            chunks.append(wall_points(w))
        self._cloud = np.vstack([ch for ch in chunks if len(ch)])

    def point_cloud(self):
        return self._cloud

    def nearest_distance(self, p):
        best = float("inf")
        if len(self.cloud):
            dx = self.cloud[:, 0] - p[0]
            dy = self.cloud[:, 1] - p[1]
            dz = self.cloud[:, 2] - p[2]
            best = math.sqrt(float((dx * dx + dy * dy + dz * dz).min()))
        for w in self.walls:
            d = obb_distance(w, p)
            if d < best:
                best = d
        return best


# ------------------------------------------------------------------ detector
REACHED = "reached"
COLLISION = "collision"
IMMOBILITY = "immobility"
TIMEOUT = "timeout"


class SingleDroneDetector(object):
    """与 dp_detector.Detector 相同的单机判据（静态障碍碰撞/停滞/到达）。"""

    def __init__(self, scenario, goal, collision_threshold=COLLISION_THRESHOLD,
                 immobility_time=IMMOBILITY_TIME, immobility_speed=IMMOBILITY_SPEED,
                 arrive_dist=ARRIVE_DIST, arrive_speed=ARRIVE_SPEED):
        self.scenario = scenario
        self.goal = goal
        self.collision_threshold = collision_threshold
        self.immobility_time = immobility_time
        self.immobility_speed = immobility_speed
        self.arrive_dist = arrive_dist
        self.arrive_speed = arrive_speed
        self.min_distance = float("inf")
        self.static_since = None
        self.max_static = 0.0

    def update(self, t, pos, vel):
        dist = self.scenario.nearest_distance(pos)
        self.min_distance = min(self.min_distance, dist)
        if dist < self.collision_threshold:
            return COLLISION
        speed = math.sqrt(sum(v * v for v in vel))
        if speed < self.immobility_speed:
            if self.static_since is None:
                self.static_since = t
            self.max_static = max(self.max_static, t - self.static_since)
            if self.max_static > self.immobility_time:
                return IMMOBILITY
        else:
            self.static_since = None
        if self.goal is not None:
            dg = math.sqrt(sum((a - b) ** 2 for a, b in zip(pos, self.goal)))
            if dg < self.arrive_dist and speed < self.arrive_speed:
                return REACHED
        return None


# ------------------------------------------------------------------ launch xml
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


# ------------------------------------------------------------------ helpers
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


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _make_cloud_msg(points, PointCloud2, PointField, rospy, frame_id="world"):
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


def run_swarm(scenario, formation, out_dir, timeout=60.0, warmup=4.0,
              map_size=(40.0, 24.0, 3.0), clearance=0.30,
              log_dir="/tmp/cafuzz_swarm", python="python3"):
    """跑一次多机 episode，返回结果 dict（含 trajectories）。"""
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField

    n = len(formation)
    os.makedirs(log_dir, exist_ok=True)
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S") + "_%d" % os.getpid()
    core_log = open(osp.join(log_dir, "roscore_%s.log" % stamp), "w")
    sim_log = open(osp.join(log_dir, "sim_%s.log" % stamp), "w")
    plan_log = open(osp.join(log_dir, "planner_%s.log" % stamp), "w")
    sim_path = osp.join(log_dir, "swarm_sim_%s.launch" % stamp)
    plan_path = osp.join(log_dir, "swarm_plan_%s.launch" % stamp)
    with open(sim_path, "w") as f:
        f.write(_sim_xml(formation, map_size))
    with open(plan_path, "w") as f:
        f.write(_plan_xml(formation, map_size))

    port = _free_port()
    os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % port
    os.environ["ROS_IP"] = "127.0.0.1"
    env = os.environ.copy()
    ros_home = env.get("ROS_HOME", "/tmp/cafuzz_ros_home")
    try:
        os.makedirs(ros_home, exist_ok=True)
    except OSError:
        pass
    env["ROS_HOME"] = ros_home

    def shell_cmd(launch_path):
        scripts = ["/opt/ros/noetic/setup.bash",
                   osp.expanduser("~/ego-planner-swarm/devel/setup.bash"),
                   osp.expanduser("~/dpfuzzer_ws/devel/setup.bash --extend")]
        prefix = " && ".join("source %s" % s for s in scripts if os.path.exists(s.split(" ")[0]))
        return ["bash", "-c", prefix + " && exec roslaunch " + launch_path]

    roscore = subprocess.Popen(["roscore", "-p", str(port)], preexec_fn=os.setsid,
                               stdout=core_log, stderr=subprocess.STDOUT, env=env)
    sim = planner = None
    pos = [None] * n
    vel = [None] * n
    samples = [[] for _ in range(n)]
    drone_status = [None] * n
    status, reason, oracle_kind = None, None, None
    min_distance = float("inf")
    min_swarm_distance = float("inf")
    failed = []

    try:
        import rosgraph
        deadline = time.time() + 15.0
        while not rosgraph.is_master_online(os.environ["ROS_MASTER_URI"]):
            if time.time() > deadline:
                raise RuntimeError("roscore did not start")
            time.sleep(0.2)

        rospy.init_node("cafuzz_swarm_episode", anonymous=True, disable_signals=True)
        pub = rospy.Publisher(CLOUD_TOPIC, PointCloud2, queue_size=1, latch=True)
        cloud = scenario.point_cloud()
        cloud_msg = _make_cloud_msg(cloud, PointCloud2, PointField, rospy)

        state = {"t0": None}

        def make_cb(i):
            def cb(msg):
                p = msg.pose.pose.position
                v = msg.twist.twist.linear
                pos[i] = np.array([p.x, p.y, p.z])
                vel[i] = np.array([v.x, v.y, v.z])
                if state["t0"] is not None:
                    t = time.time() - state["t0"]
                    acc = np.zeros(3)
                    if samples[i]:
                        dt = t - samples[i][-1][0]
                        if dt > 1e-3:
                            acc = (vel[i] - samples[i][-1][4:7]) / dt
                    samples[i].append(np.concatenate(
                        ([t], pos[i], vel[i], acc)))
            return cb

        for i in range(n):
            rospy.Subscriber("/drone_%d_%s" % (i, ODOM_TOPIC), Odometry,
                             make_cb(i), queue_size=50)

        for _ in range(10):
            cloud_msg.header.stamp = rospy.Time.now()
            pub.publish(cloud_msg)
            time.sleep(0.1)

        sim = subprocess.Popen(shell_cmd(sim_path), preexec_fn=os.setsid,
                               stdout=sim_log, stderr=subprocess.STDOUT, env=env)
        deadline = time.time() + 25.0
        while any(p is None for p in pos):
            if sim.poll() is not None:
                status, reason = "error", "simulator exited"
                break
            if time.time() > deadline:
                status, reason = "error", "no swarm odometry"
                break
            cloud_msg.header.stamp = rospy.Time.now()
            pub.publish(cloud_msg)
            time.sleep(0.1)
        if status is None:
            warm_end = time.time() + warmup
            while time.time() < warm_end:
                if sim.poll() is not None:
                    status, reason = "error", "simulator exited"
                    break
                cloud_msg.header.stamp = rospy.Time.now()
                pub.publish(cloud_msg)
                time.sleep(0.1)

        if status is None:
            planner = subprocess.Popen(shell_cmd(plan_path), preexec_fn=os.setsid,
                                       stdout=plan_log, stderr=subprocess.STDOUT, env=env)
            state["t0"] = time.time()
            for i in range(n):
                samples[i] = []
            detectors = [SingleDroneDetector(scenario, d["goal"]) for d in formation]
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
                    status, reason = "error", "simulator/planner exited"
                    break
                if any(p is None for p in pos) or not samples[0]:
                    rate.sleep()
                    continue

                t = now - start
                reached = 0
                for i in range(n):
                    if drone_status[i] == "reached":
                        reached += 1
                        continue        # 到达机悬停：不判 immobility，仍参与机间距离
                    kind = detectors[i].update(t, pos[i], vel[i])
                    if kind == COLLISION:
                        drone_status[i] = "collision_obstacle"
                        status, oracle_kind = "collision", "obstacle_collision"
                        reason = "drone %d static collision" % i
                        failed = [i]
                        break
                    if kind == IMMOBILITY:
                        drone_status[i] = "immobility"
                        status, oracle_kind = "immobility", "immobility"
                        reason = "drone %d immobility" % i
                        failed = [i]
                        break
                    if kind == REACHED:
                        drone_status[i] = "reached"
                    if drone_status[i] == "reached":
                        reached += 1
                min_distance = min(min_distance,
                                   min(d.min_distance for d in detectors))
                if status:
                    break

                # 机间距离：到达后的悬停机也参与（作为静态障碍）
                for i in range(n):
                    for j in range(i + 1, n):
                        d = float(np.linalg.norm(pos[i] - pos[j]))
                        min_swarm_distance = min(min_swarm_distance, d)
                        if d < clearance:
                            status, oracle_kind = "collision", "drone_drone_collision"
                            reason = "drone %d and %d too close (%.2f m)" % (i, j, d)
                            failed = [i, j]
                            for k in failed:
                                if drone_status[k] != "reached":
                                    drone_status[k] = "collision_drone"
                                else:
                                    # 到达机被撞也算该机的碰撞类别
                                    drone_status[k] = "collision_drone_reached"
                            break
                    if status:
                        break
                if status:
                    break

                if reached == n:
                    status, reason = "reached", "all drones reached"
                    break
                if t > timeout:
                    status, oracle_kind, reason = "timeout", "timeout", "not all drones reached"
                    for i in range(n):
                        if drone_status[i] is None:
                            drone_status[i] = "timeout"
                    failed = [i for i in range(n) if drone_status[i] == "timeout"]
                    break
                rate.sleep()
    except Exception as exc:  # 基础设施异常：显式返回 error，父进程再决定是否重试
        status, reason = "error", "%s: %s" % (type(exc).__name__, exc)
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

    trajs = [np.asarray(s) if s else np.zeros((0, 10)) for s in samples]
    durations = [float(t[-1][0]) if len(t) else 0.0 for t in trajs]
    drones = []
    for i, d in enumerate(formation):
        st = drone_status[i] if drone_status[i] is not None else "incomplete"
        drones.append({
            "id": i,
            "init": list(d["init"]),
            "goal": list(d["goal"]),
            "status": st,
            "duration": durations[i],
            "n_samples": int(len(trajs[i])),
            "min_distance": float(detectors[i].min_distance)
            if status is not None and "detectors" in locals() else None,
        })
    flat = np.vstack([t for t in trajs if len(t)]) if any(len(t) for t in trajs) else np.zeros((0, 10))
    if not np.isfinite(min_distance):
        min_distance = None
    if not np.isfinite(min_swarm_distance):
        min_swarm_distance = None
    result = {
        "result": status or "error",
        "reason": reason,
        "oracle_kind": oracle_kind,
        "failed_drones": failed,
        "duration": float(flat[-1][0]) if len(flat) else 0.0,
        "min_distance": min_distance,
        "min_swarm_distance": min_swarm_distance,
        "n_walls": len(scenario.walls),
        "n_samples": int(len(flat)),
        "drones": drones,
        "trajectories": trajs,
    }
    np.savez(osp.join(out_dir, "trajectories.npz"),
             **{"drone_%d" % i: t for i, t in enumerate(trajs)})
    meta = {k: v for k, v in result.items() if k != "trajectories"}
    with open(osp.join(out_dir, "result.json"), "w") as f:
        json.dump(meta, f, ensure_ascii=False)
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--walls", required=True, help="所有静态 OBB 墙（含地图固定墙+插入墙）json")
    ap.add_argument("--formation", required=True, help="3 机 formation json")
    ap.add_argument("--cloud", default=None, help="基础点云 .npy（map3 才需要）")
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--warmup", type=float, default=4.0)
    ap.add_argument("--map-size", nargs=3, type=float, default=[40.0, 24.0, 3.0])
    ap.add_argument("--clearance", type=float, default=0.30,
                    help="机间碰撞阈值（两机中心距，m）")
    ap.add_argument("--log-dir", default="/tmp/cafuzz_swarm")
    args = ap.parse_args()

    if args.cloud:
        raw = np.load(args.cloud)
        cloud = raw.reshape(-1, 3) if raw.ndim != 2 else raw[:, :3]
    else:
        cloud = np.zeros((0, 3))
    with open(args.walls, "r") as f:
        walls = json.load(f)
    with open(args.formation, "r") as f:
        formation = json.load(f)
    scenario = CloudScenario(cloud, walls)
    res = run_swarm(scenario, formation, args.out, timeout=args.timeout,
                    warmup=args.warmup, map_size=tuple(args.map_size),
                    clearance=args.clearance, log_dir=args.log_dir)
    print("SWARM_EPISODE result=%s kind=%s reason=%s min_swarm=%s n=%d" % (
        res["result"], res.get("oracle_kind"), res.get("reason"),
        res.get("min_swarm_distance"), res.get("n_samples")))


if __name__ == "__main__":
    main()
