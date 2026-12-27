# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Turn joint targets into small steps. No ROS imports.

arm_safety limits how far one command may move a joint, and arm_sim_driver
reads a joint missing from a command as zero. A web page sends one joint at a
time, once. This keeps the goal and sends every joint until it is reached.
"""


class ArmRamp:
    def __init__(self, joint_names, max_step_rad=0.05):
        self.joint_names = list(joint_names)
        self.max_step = float(max_step_rad)
        self.measured = None
        self.goal = None
        self.command = None
        self.estopped = False

    def on_feedback(self, names, positions):
        sample = dict(zip(names, positions))
        if all(name in sample for name in self.joint_names):
            self.measured = {name: float(sample[name]) for name in self.joint_names}

    def on_target(self, names, positions):
        if self.estopped or self.measured is None:
            return
        wanted = {
            name: float(position)
            for name, position in zip(names, positions)
            if name in self.joint_names
        }
        if not wanted:
            return
        if self.goal is None:
            self.command = dict(self.measured)
            self.goal = dict(self.measured)
        self.goal.update(wanted)

    def drop(self):
        self.goal = None
        self.command = None

    def on_emergency_stop(self, active):
        self.estopped = bool(active)
        self.drop()

    def step(self):
        """Return positions to publish now, or None when there is nothing to do."""
        if self.goal is None:
            return None
        for name in self.joint_names:
            delta = self.goal[name] - self.command[name]
            delta = max(-self.max_step, min(self.max_step, delta))
            self.command[name] += delta
        positions = [self.command[name] for name in self.joint_names]
        if all(abs(self.goal[n] - self.command[n]) < 1e-6 for n in self.joint_names):
            self.drop()
        return positions
