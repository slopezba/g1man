#!/usr/bin/env python3
"""Exercise the runtime zip tie scene at the production timestep without DDS."""

from pathlib import Path

import mujoco as mj
import numpy as np

from config import ROBOT_SCENE, SIMULATE_DT
from standing_pose import BODY_MOTOR_COUNT, HAND_ANGLES, HAND_KD, HAND_KP, STANDING_ANGLES
from zip_tie import GRASP_SITES, HEAD, ZipTie


def errors(data):
    return np.array([np.linalg.norm(data.site(hand).xpos - data.site(tie).xpos)
                     for hand, tie in GRASP_SITES])


def main():
    tie = ZipTie(Path(__file__).with_name(ROBOT_SCENE), SIMULATE_DT)
    model = tie.model
    data = mj.MjData(model)
    tie.place_standing(data)
    initial = errors(data)
    print(f'Initial left/right weld errors (mm): {initial * 1000}')
    mass = sum(model.body(name).mass[0] for name in (HEAD, *tie.segment_names))
    print(f'Zip tie mass (g): {1000 * mass:.3f}')
    peak_errors = initial
    peak_speed = 0.
    segment_ids = [model.body(name).id for name in tie.segment_names]
    velocity = np.empty(6)
    for _ in range(round(3 / SIMULATE_DT)):
        body = slice(BODY_MOTOR_COUNT)
        hands = slice(BODY_MOTOR_COUNT, None)
        data.ctrl[body] = 70 * (STANDING_ANGLES - data.qpos[tie.motor_qpos[body]]) - 4 * data.qvel[tie.motor_dofs[body]]
        data.ctrl[hands] = (HAND_KP * (HAND_ANGLES - data.qpos[tie.motor_qpos[hands]])
                            - HAND_KD * data.qvel[tie.motor_dofs[hands]])
        # An external upright support isolates the grasp from balance control.
        data.qfrc_applied[:3] = 1000 * (model.qpos0[:3] - data.qpos[:3]) - 120 * data.qvel[:3]
        data.qfrc_applied[3:6] = -70 * data.qpos[4:7] - 5 * data.qvel[3:6]
        mj.mj_step(model, data)
        mj.mj_forward(model, data)
        if not all(np.isfinite(values).all() for values in (data.qpos, data.qvel, data.qacc)):
            raise SystemExit('Non-finite physics state')
        peak_errors = np.maximum(peak_errors, errors(data))
        for body_id in segment_ids:
            mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, body_id, velocity, 0)
            peak_speed = max(peak_speed, np.linalg.norm(velocity[3:]))
    print(f'Sim time: {data.time:.3f} s, final pelvis height: {data.qpos[2]:.3f} m')
    print(f'Final left/right weld errors (mm): {errors(data) * 1000}')
    print(f'Peak left/right weld errors (mm): {peak_errors * 1000}')
    print(f'Peak segment linear speed: {peak_speed:.3f} m/s')
    print(f'Physics warnings: {data.warning.number.sum()}')
    if max(peak_errors) >= 0.005 or peak_speed >= 1 or data.warning.number.sum():
        raise SystemExit('Zip tie physics check failed')

    data.qpos[:2] += [0.2, -0.3]
    xy = data.qpos[:2].copy()
    data.eq_active[:] = False
    tie.place_standing(data)
    print(f'Reset left/right weld errors (mm): {errors(data) * 1000}')
    assert np.array_equal(data.qpos[:2], xy)
    assert np.all(data.eq_active)
    assert max(errors(data)) < 1e-8


if __name__ == '__main__':
    main()
