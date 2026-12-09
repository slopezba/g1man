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

# Thumb opposition and distal finger flexion in the zip-tie scene.
GRASP_POSE_LEFT = (0.112020, 0.643780, 0.997048, -0.835114, -1.195131, -0.721917, -1.366926)
GRASP_POSE_RIGHT = (-0.040689, -0.624559, -1.088481, 0.834313, 0.837935, 0.678682, 1.743890)
GRASP_ANGLES = GRASP_POSE_LEFT + GRASP_POSE_RIGHT
GRASP_KP = 8.0
GRASP_KD = 0.1
