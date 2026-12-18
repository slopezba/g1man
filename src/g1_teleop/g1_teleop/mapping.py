"""Map Xbox-style Joy samples to edges and hand velocities without ROS."""

from dataclasses import dataclass
from math import isfinite

ZERO = (0.,) * 6
AXES = dict(hat_horizontal=6, hat_vertical=7, surge=4, sway=3, heave=1, yaw=0, roll=3, pitch=4, lt=2, rt=5)
BUTTONS = dict(lb=4, rb=5, y=3, x=2, b=1)
SCALES = dict(surge=1., sway=-1., heave=1., yaw=-1., roll=-1., pitch=-1.)


@dataclass(frozen=True)
class Edges:
    toggle: bool = False
    hand: int | None = None
    enable: bool = False
    nominal: int | None = None
    group: int | None = None


class JoyMapping:
    def __init__(self, axes=AXES, buttons=BUTTONS, scales=SCALES,
                 linear_gain=0.2, angular_gain=0.2, timeout=0.5):
        self.axes = axes
        self.buttons = buttons
        self.scales = scales
        self.linear_gain = linear_gain
        self.angular_gain = angular_gain
        self.timeout = timeout
        self.last_input = float('-inf')
        self.values = ()
        self.lb = False
        self.toggle = False
        self.hat_combo = None
        self.nominal_combo = None
        self.group_combo = None
        self.joint_group = 0

    def axis(self, name):
        index = self.axes.get(name, -1)
        if 0 <= index < len(self.values) and isfinite(self.values[index]):
            return self.values[index]
        return 0.

    def ingest(self, axes, buttons, now):
        def pressed(name):
            index = self.buttons.get(name, -1)
            return 0 <= index < len(buttons) and bool(buttons[index])

        self.values = axes
        self.last_input = now
        self.lb = pressed('lb')
        rb = pressed('rb')
        toggle = rb and pressed('y')
        hat = self.axis('hat_horizontal')
        combo = (0 if hat > 0 else 1, rb) if abs(hat) > 0.5 and rb != self.lb else None
        x, b = pressed('x'), pressed('b')
        nominal = (0 if x else 1) if x != b and not (rb or self.lb) else None
        vertical = self.axis('hat_vertical')
        group = None
        if not (rb or self.lb):
            if abs(hat) > 0.5:
                group = 0 if hat > 0 else 2
            elif vertical > 0.5:
                group = 1
        hand, enable = combo if combo is not None and combo != self.hat_combo else (None, False)
        edges = Edges(toggle and not self.toggle, hand, enable,
                      nominal if nominal != self.nominal_combo else None,
                      group if group != self.group_combo else None)
        self.nominal_combo, self.group_combo = nominal, group
        self.toggle, self.hat_combo = toggle, combo
        return edges

    def joint_velocity(self, now, axes, scales, deadzone):
        velocity = [0.] * 7
        if now - self.last_input >= self.timeout:
            return velocity
        first = 3 * self.joint_group
        for index in range(first, min(first + 3, 7)):
            axis = axes[index]
            if not 0 <= axis < len(self.values) or not isfinite(self.values[axis]):
                return [0.] * 7
            value = self.values[axis]
            if abs(value) >= deadzone:
                velocity[index] = value * scales[index]
        return velocity

    def hand_velocity(self, now):
        if now - self.last_input >= self.timeout:
            return 0.
        indices = [self.axes[name] for name in ('lt', 'rt')]
        if not all(0 <= index < len(self.values) and isfinite(self.values[index])
                   for index in indices):
            return 0.
        left, right = (min(1., max(0., (1. - self.values[index]) * 0.5))
                       for index in indices)
        return right - left

    def velocity(self, now):
        if now - self.last_input >= self.timeout:
            return ZERO

        def scaled(axis):
            return self.axis(axis) * self.scales[axis]

        if self.lb:
            return (0., 0., 0., scaled('roll') * self.angular_gain,
                    -scaled('pitch') * self.angular_gain, 0.)
        x, y, z = (scaled(axis) * self.linear_gain for axis in ('surge', 'sway', 'heave'))
        return (x, y, -z, 0., 0., scaled('yaw') * self.angular_gain)

class HandClosure:
    def __init__(self, open_pose, closed_pose, initial):
        if any(len(pose) != 7 or not all(map(isfinite, pose)) for pose in (open_pose, closed_pose)):
            raise ValueError('Each hand pose must contain seven finite joint angles')
        self.open_pose = open_pose
        self.closed_pose = closed_pose
        self.closure = initial
        self.commanded = False

    def advance(self, delta):
        if delta:
            self.commanded = True
            self.closure = min(1., max(0., self.closure + delta))

    def positions(self):
        return [start + self.closure * (end - start)
                for start, end in zip(self.open_pose, self.closed_pose)]


class NominalControl:
    def __init__(self, names, preset):
        if len(names) != 7 or len(set(names)) != 7 or len(preset) != 7:
            raise ValueError('Nominal control requires seven distinct joints and targets')
        self.names = list(names)
        self.preset = list(preset)
        self.target = list(preset)
        self.measured = None
        self.received = float('-inf')
        self.moving = False

    def feedback(self, names, positions, now):
        if not any(name in names for name in self.names):
            return
        self.measured = None
        if any(names.count(name) != 1 for name in self.names):
            return
        indices = [names.index(name) for name in self.names]
        if all(i < len(positions) and isfinite(positions[i]) for i in indices):
            self.measured = [positions[i] for i in indices]
            self.received = now

    def command(self, velocity, now, timeout):
        fresh = self.measured is not None and now - self.received < timeout
        if not fresh:
            velocity = [0.] * 7
        moving = any(velocity)
        if not (moving or self.moving):
            return None
        if fresh:
            self.target = list(self.measured)
        self.moving = moving
        return self.target, velocity

    def restore(self):
        self.target = list(self.preset)
        self.moving = False
        return self.target, [0.] * 7
