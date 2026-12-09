#!/usr/bin/env python3
"""Check zip-tie standing, motion and release using the production bridge step."""

import argparse
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from config import ROBOT_SCENE, SIMULATE_DT
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandCmd_, MotorCmd_

from standing_pose import (GRASP_KD, GRASP_KP, GRASP_POSE_LEFT, LEFT_HAND_ANGLES,
                           STANDING_ANGLES)
from unitree_sdk2py_bridge import UnitreeSdk2Bridge
from zip_tie import GRASP_SITES, HANDS, HEAD, PAD_LINKS, ZipTie

POLICY_DIR = Path(__file__).resolve().parents[1]
KP = np.array([40.18, 99.10, 40.18, 99.10, 28.50, 28.50] * 2
              + [40.18, 28.50, 28.50] + ([14.25] * 4 + [16.78] * 3) * 2)
KD = np.array([2.56, 6.31, 2.56, 6.31, 1.81, 1.81] * 2
              + [2.56, 1.81, 1.81] + ([0.91] * 4 + [1.07] * 3) * 2)
ARM_JOINTS = range(15, 29)
MOTION_JOINTS = [15, 18, 22, 25]


def relative_positions(data):
    return np.array([palm.xmat.reshape(3, 3).T @ (data.site(site).xpos - palm.xpos)
                     for palm, (_, site) in zip(map(data.body, HANDS), GRASP_SITES)])


def initial_pad_contacts(tie):
    data = mj.MjData(tie.model)
    tie.place_standing(data)
    penetration = {}
    for contact in data.contact:
        pad = tie.model.geom(contact.geom[0]).name
        if pad.endswith('_grasp_pad'):
            depth = max(0., -contact.dist)
            penetration[pad] = max(penetration.get(pad, 0.), depth)

    expected = {f'{side}_{finger}_grasp_pad' for side in ('left', 'right') for finger in PAD_LINKS}
    print(f'Initial grasp contacts {len(penetration)}/{len(expected)} pads, '
          f'maximum penetration {1000 * max(penetration.values(), default=0.):.2f} mm')
    return penetration.keys() == expected and max(penetration.values()) < 0.001


def head_height(data):
    pelvis = data.body('pelvis')
    return pelvis.xmat.reshape(3, 3)[:, 2] @ (data.site(HEAD).xpos - pelvis.xpos)


def run(tie, trial, duration):
    from run_sim_ai_g1 import HolosomaLocomotion, quaternion_to_gravity

    model = tie.model
    data = mj.MjData(model)
    tie.place_standing(data)
    initial = relative_positions(data)
    bridge = UnitreeSdk2Bridge(model, data, grasp=True, grasp_preload=tie.grasp_preload, dds=False)
    assert not bridge.step_simulation(wait_for_low_cmd=True)
    policy = HolosomaLocomotion(str(POLICY_DIR / 'fastsac_g1_29dof.onnx'))
    peak_drift = np.zeros(2)
    dropped = np.zeros(2, dtype=bool)
    height = data.qpos[2]
    finite = True
    dt = model.opt.timestep
    policy_steps = round(1 / (policy.control_freq * dt))
    print(f'{trial.capitalize()} head z in pelvis at 0 s: {head_height(data):+.4f} m', flush=True)
    for step in range(round(duration / dt)):
        now = step * dt
        if step % policy_steps == 0:
            state = bridge.read_low_state()
            # Match the float32 values on the live LowState DDS wire.
            state = type(state).deserialize(state.serialize())
            observation = dict(joint_pos=[motor.q for motor in state.motor_state[:29]],
                               joint_vel=[motor.dq for motor in state.motor_state[:29]],
                               gyro=state.imu_state.gyroscope,
                               gravity=quaternion_to_gravity(state.imu_state.quaternion))
            mask = ARM_JOINTS if trial == 'motion' else ()
            target = policy.get_target_positions(observation, dict(vx=0, vy=0, yaw=0), mask)
            if trial == 'motion':
                target[15:] = STANDING_ANGLES[15:]
                if now > 2:
                    elapsed = now - 2
                    phase = elapsed * (2 * np.pi / 3)
                    ramp = min(1., elapsed / 0.5, (6 - elapsed) / 0.5)
                    target[MOTION_JOINTS] += 0.25 * np.sin(phase) * (1 - np.cos(np.pi * ramp)) / 2
            command = unitree_hg_msg_dds__LowCmd_()
            for motor, position, kp, kd in zip(command.motor_cmd, target, KP, KD):
                motor.mode, motor.q, motor.kp, motor.kd = 1, float(position), float(kp), float(kd)
            bridge.LowCmdHandler(type(command).deserialize(command.serialize()))
        if trial == 'release' and now >= 2 and step % round(0.05 / dt) == 0:
            closure = max(0., 3 - now)
            motors = [MotorCmd_(mode=1, q=start + closure * (end - start), dq=0., tau=0.,
                                kp=GRASP_KP, kd=GRASP_KD, reserve=0)
                      for start, end in zip(LEFT_HAND_ANGLES, GRASP_POSE_LEFT)]
            command = HandCmd_(motor_cmd=motors, reserve=[0] * 4)
            bridge.hands[0].receive_command(type(command).deserialize(command.serialize()), now=now)
        bridge.step_simulation(wait_for_low_cmd=True, now=now)
        finite = all(np.isfinite(v).all() for v in (data.qpos, data.qvel, data.qacc))
        if not finite:
            break
        mj.mj_kinematics(model, data)
        peak_drift = np.maximum(peak_drift, np.linalg.norm(relative_positions(data) - initial, axis=1))
        for index, (hand_site, tie_site) in enumerate(GRASP_SITES):
            dropped[index] |= data.site(tie_site).xpos[2] < data.site(hand_site).xpos[2] - 0.05
        height = min(height, data.qpos[2])
        if (step + 1) % round(2 / dt) == 0:
            print(f'  Head z at {data.time:.0f} s: {head_height(data):+.4f} m', flush=True)
        if data.warning.number.sum():
            break

    qacc_warnings = int(data.warning[mj.mjtWarning.mjWARN_BADQACC].number)
    warnings = int(data.warning.number.sum())
    print(f'{trial.capitalize()} ({data.time:.2f} s)')
    for side, drift, drop in zip(('Left head', 'Right strip'), peak_drift, dropped):
        print(f'  {side} maximum palm-relative drift {1000 * drift:.2f} mm, dropped {bool(drop)}')
    print(f'  Minimum pelvis height {height:.3f} m, non-finite state {not finite}, '
          f'QACC warnings {qacc_warnings}, total warnings {warnings}')
    if trial == 'release':
        opened = max(abs(data.qpos[tie.motor_qpos[29:36]] - LEFT_HAND_ANGLES))
        print(f'  Left open-pose error {opened:.3f} rad')
        pads = {model.geom(contact.geom[0]).name for contact in data.contact
                if model.geom(contact.geom[1]).name.startswith('brida_strip_')}
        still_pinched = ('right_thumb_2_grasp_pad' in pads
                         and bool(pads & {'right_index_1_grasp_pad', 'right_middle_1_grasp_pad'}))
        print(f'  Right strip still pinched {still_pinched}')
        return (finite and warnings == 0 and opened < 0.1 and dropped[0]
                and not dropped[1] and still_pinched)
    data.qpos[:2] += [0.2, -0.3]
    xy = data.qpos[:2].copy()
    data.eq_active[:] = False
    tie.place_standing(data)
    assert np.array_equal(data.qpos[:2], xy)
    assert np.array_equal(data.eq_active, model.eq_active0)
    np.testing.assert_allclose(relative_positions(data), initial, atol=1e-8)
    return finite and warnings == 0 and not dropped.any() and max(peak_drift) < 0.015


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--grasp-assist', action='store_true')
    parser.add_argument('--standing-seconds', type=int, default=8)
    parser.add_argument('--trial', choices=['standing', 'motion', 'release'])
    args = parser.parse_args()
    if args.standing_seconds < 8:
        parser.error('--standing-seconds must be at least 8')
    if args.grasp_assist and args.trial == 'release':
        parser.error('release requires contact grasp')
    sys.path.insert(0, str(POLICY_DIR))
    tie = ZipTie(Path(__file__).with_name(ROBOT_SCENE), SIMULATE_DT, args.grasp_assist)
    assert tie.model.neq == (2 if args.grasp_assist else 0)
    print(f'Grasp assist {"on" if args.grasp_assist else "off"}')
    contact_ok = args.grasp_assist or initial_pad_contacts(tie)
    trials = [args.trial] if args.trial else ['standing', 'motion']
    if not args.trial and not args.grasp_assist:
        trials.append('release')
    durations = {'standing': args.standing_seconds, 'motion': 8, 'release': 20}
    results = [run(tie, trial, durations[trial]) for trial in trials]
    if not contact_ok or not all(results):
        raise SystemExit('Zip tie grasp check failed')


if __name__ == '__main__':
    main()
