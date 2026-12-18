"""FastSAC standing joint angles in Unitree motor order."""

STANDING_ANGLES = (
    -0.312, 0., 0., 0.669, -0.363, 0.,
    -0.312, 0., 0., 0.669, -0.363, 0.,
    0., 0., 0.,
    # Left arm solved so that the zip-tie head insertion axes equal the left
    # grasping frame rotated 180 deg about X (see zip_tie.py).
    -0.1377, 0.3795, -0.9164, -0.0375, -1.2844, -0.4119, 0.1807,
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

# The left thumb opposes the index and middle fingers across the support's
# 25 mm Z faces. The right pads oppose each other across the strip thickness.
GRASP_POSE_LEFT = (-0.18695814, 1.04719755, 0.94719369, -0.14226136,
                   -1.32679801, -0.86516510, -0.00000141)
GRASP_POSE_RIGHT = (-0.26806372, -0.26002416, -1.53996340, 0.29412204,
                    1.74532925, 0.00390246, 1.74532925)
GRASP_ANGLES = GRASP_POSE_LEFT + GRASP_POSE_RIGHT
GRASP_KP = 8.0
GRASP_KD = 0.1
