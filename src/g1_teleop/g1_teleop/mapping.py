"""Map Xbox-style Joy samples to edges and hand velocities without ROS."""

from dataclasses import dataclass
from math import isfinite

ZERO = (0.,) * 6
AXES = dict(hat_horizontal=6, surge=4, sway=3, heave=1, yaw=0, roll=3, pitch=4)
BUTTONS = dict(lb=4, rb=5, y=3)
SCALES = dict(surge=1., sway=-1., heave=1., yaw=-1., roll=-1., pitch=-1.)


@dataclass(frozen=True)
class Edges:
    toggle: bool = False
    hand: int | None = None
    enable: bool = False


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

    def axis(self, name):
        index = self.axes[name]
        if 0 <= index < len(self.values) and isfinite(self.values[index]):
            return self.values[index]
        return 0.

    def ingest(self, axes, buttons, now):
        def pressed(name):
            index = self.buttons[name]
            return 0 <= index < len(buttons) and bool(buttons[index])

        self.values = axes
        self.last_input = now
        self.lb = pressed('lb')
        rb = pressed('rb')
        toggle = rb and pressed('y')
        hat = self.axis('hat_horizontal')
        combo = (0 if hat > 0 else 1, rb) if abs(hat) > 0.5 and rb != self.lb else None
        edges = Edges(toggle=toggle and not self.toggle)
        if combo is not None and combo != self.hat_combo:
            edges = Edges(edges.toggle, *combo)
        self.toggle, self.hat_combo = toggle, combo
        return edges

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
