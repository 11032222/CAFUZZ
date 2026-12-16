#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Misbehavior detector of DPFuzzer (Section III-D).

Three test oracles are implemented exactly as described in the paper:

  * collision  : distance between the drone center and the nearest obstacle
                 surface < 0.15 m (0.3 m wheelbase drone).
  * immobility : the drone does not move for more than 10 s.
  * timeout    : the drone does not reach the destination within the time
                 budget (25 s in the paper, configurable).
"""

import math

COLLISION_THRESHOLD = 0.15
IMMOBILITY_TIME = 10.0
IMMOBILITY_SPEED = 0.10
TIMEOUT = 25.0
ARRIVE_DIST = 0.40
ARRIVE_SPEED = 0.30

COLLISION = "collision"
IMMOBILITY = "immobility"
TIMEOUT_KIND = "timeout"
REACHED = "reached"
ERROR = "error"


class Detector(object):
    def __init__(self, scenario, goal,
                 collision_threshold=COLLISION_THRESHOLD,
                 immobility_time=IMMOBILITY_TIME,
                 immobility_speed=IMMOBILITY_SPEED,
                 timeout=TIMEOUT,
                 arrive_dist=ARRIVE_DIST,
                 arrive_speed=ARRIVE_SPEED):
        self.scenario = scenario
        self.goal = goal
        self.collision_threshold = collision_threshold
        self.immobility_time = immobility_time
        self.immobility_speed = immobility_speed
        self.timeout = timeout
        self.arrive_dist = arrive_dist
        self.arrive_speed = arrive_speed

        self.min_distance = float("inf")
        self.static_since = None
        self.max_static = 0.0

    def update(self, t, pos, vel):
        """Feed one sample, return a misbehavior tag or ``None``."""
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

        if t > self.timeout:
            return TIMEOUT_KIND

        if self.goal is not None:
            dg = math.sqrt(sum((a - b) ** 2 for a, b in zip(pos, self.goal)))
            if dg < self.arrive_dist and speed < self.arrive_speed:
                return REACHED
        return None
