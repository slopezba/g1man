"""FastSAC standing joint angles in Unitree motor order."""

STANDING_ANGLES = (
    -0.312, 0., 0., 0.669, -0.363, 0.,
    -0.312, 0., 0., 0.669, -0.363, 0.,
    0., 0., 0.,
    0.2, 0.2, 0., 0.6, 0., 0., 0.,
    0.2, -0.2, 0., 0.6, 0., 0., 0.,
)


BODY_MOTOR_COUNT = len(STANDING_ANGLES)
HAND_SIDES = ('left', 'right')
FINGER_ORDER = ('thumb_0', 'thumb_1', 'thumb_2', 'middle_0', 'middle_1', 'index_0', 'index_1')
HAND_JOINT_NAMES = tuple(
    f'{side}_hand_{finger}_joint' for side in HAND_SIDES for finger in FINGER_ORDER
)
LEFT_HAND_ANGLES = (0., 0.314159, 0.523599, -0.471239, -0.523599, -0.471239, -0.523599)
HAND_ANGLES = LEFT_HAND_ANGLES + tuple(-angle for angle in LEFT_HAND_ANGLES)
HAND_KP = 1.0
HAND_KD = 0.04

# The left thumb opposes the index and middle fingers across the 35 mm
# support axis. The right finger pads oppose each other across the strip.
GRASP_POSE_LEFT = (0.23416575, 0.95284408, 0.87416599, -1.37174174,
                   -0.42539162, -0.93753263, -1.32324975)
GRASP_POSE_RIGHT = (0.00786357, -0.65332496, -1.03365272, 1.01626242,
                    0.32988375, 0.73714142, 1.66365481)
GRASP_ANGLES = GRASP_POSE_LEFT + GRASP_POSE_RIGHT
GRASP_KP = 8.0
GRASP_KD = 0.1
