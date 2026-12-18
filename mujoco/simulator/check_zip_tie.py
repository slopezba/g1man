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

from standing_pose import GRASP_ANGLES, GRASP_KD, GRASP_KP, HAND_ANGLES, STANDING_ANGLES
from unitree_sdk2py_bridge import UnitreeSdk2Bridge
from zip_tie import GRASP_FROM_TIP, GRASP_SITES, HANDS, HEAD, PAD_LINKS, STRIP_GRIP, TIP, ZipTie

POLICY_DIR = Path(__file__).resolve().parents[1]
KP = np.array([40.18, 99.10, 40.18, 99.10, 28.50, 28.50] * 2
              + [40.18, 28.50, 28.50] + ([14.25] * 4 + [16.78] * 3) * 2)
KD = np.array([2.56, 6.31, 2.56, 6.31, 1.81, 1.81] * 2
              + [2.56, 1.81, 1.81] + ([0.91] * 4 + [1.07] * 3) * 2)
ARM_JOINTS = range(15, 29)
MOTION_JOINTS = [15, 18, 22, 25]
RELEASE_HAND = {'release': 0, 'release-right': 1, 'reclose-right': 1}
HOLD_TRIALS = ('standing', 'motion')
ASSIST_ONLY_TRIAL = 'release-both'
OPEN_AT = 2.0
RECLOSE_AT = 2.40


def relative_positions(data):
    return np.array([palm.xmat.reshape(3, 3).T @ (data.site(site).xpos - palm.xpos)
                     for palm, site in zip(map(data.body, HANDS), (HEAD, STRIP_GRIP))])


def pad_contacts(model, data):
    penetration = {}
    for contact in data.contact:
        for geom in contact.geom:
            pad = model.geom(geom).name
            if pad.endswith('_grasp_pad'):
                depth = max(0., -contact.dist)
                penetration[pad] = max(penetration.get(pad, 0.), depth)
    return penetration


def pinching(contacts, side):
    return (f'{side}_thumb_2_grasp_pad' in contacts
            and any(f'{side}_{finger}_grasp_pad' in contacts for finger in PAD_LINKS[1:]))


def initial_pad_contacts(tie):
    data = mj.MjData(tie.model)
    tie.place_standing(data)
    penetration = pad_contacts(tie.model, data)
    expected = {f'{side}_{finger}_grasp_pad' for side in ('left', 'right') for finger in PAD_LINKS}
    print(f'Initial grasp contacts {len(penetration)}/{len(expected)} pads, '
          f'maximum penetration {1000 * max(penetration.values(), default=0.):.2f} mm')
    return penetration.keys() == expected and max(penetration.values()) < 0.0015


def print_geometry(tie):
    data = mj.MjData(tie.model)
    tie.place_standing(data)
    positions = relative_positions(data) * 1000
    print(f'Left support and right strip grip in their palms (mm)\n{positions.round(2)}')
    palm = data.body(HANDS[0])
    palm_inverse = palm.xmat.reshape(3, 3).T
    buckle = data.site(GRASP_SITES[0][1])
    outgoing = -palm_inverse @ buckle.xmat.reshape(3, 3)[:, 2]
    print(f'Left buckle in palm (mm) {(1000 * palm_inverse @ (buckle.xpos - palm.xpos)).round(2)}, '
          f'outgoing strip direction {outgoing.round(3)}')
    tail = np.linalg.norm(data.site(TIP).xpos - data.site(STRIP_GRIP).xpos)
    np.testing.assert_allclose(tail, GRASP_FROM_TIP, atol=1e-8)
    root = data.body(tie.segment_names[0]).xpos
    chord = np.linalg.norm(data.site(STRIP_GRIP).xpos - root)
    print(f'Root-to-grip chord {chord * 1000:.2f} mm, straight free tail {tail * 1000:.2f} mm')


def check_brida_geometry(tie):
    from builtin_interfaces.msg import Time

    from zip_tie import GRASPING_FRAMES, GRASPING_OFFSETS
    from zip_tie_ros import facing_offset_poses

    data = mj.MjData(tie.model)
    tie.place_standing(data)
    head_rotation = data.site(HEAD).xmat.reshape(3, 3)
    buckle = data.site(GRASP_SITES[0][1])
    tip = data.site(TIP)
    last_joint = data.body(tie.segment_names[-1])
    tip_segment = tip.xpos - last_joint.xpos
    tip_direction = tip_segment / np.linalg.norm(tip_segment)
    # Girona500 uses the buckle origin plus 5.1 mm along asset Z, with
    # the slot pointing along asset -Y. The tip follows the final segment.
    expected = ((buckle.xpos + 0.0051 * head_rotation[:, 2], -head_rotation[:, 1],
                 head_rotation[:, 0]),
                (tip.xpos, tip_direction, tip.xmat.reshape(3, 3)[:, 0]))

    positions = []
    for msg, frame, palm_name, offset, (position, direction, width_axis) in zip(
        facing_offset_poses(data, Time()), GRASPING_FRAMES, HANDS, GRASPING_OFFSETS, expected,
    ):
        assert msg.header.frame_id == frame
        palm = data.body(palm_name)
        palm_rotation = palm.xmat.reshape(3, 3)
        p, q = msg.pose.position, msg.pose.orientation
        quat = np.array([q.w, q.x, q.y, q.z])
        np.testing.assert_allclose(np.linalg.norm(quat), 1., atol=1e-12, rtol=0.)
        rotation = np.empty(9)
        mj.mju_quat2Mat(rotation, quat)
        axes = rotation.reshape(3, 3)
        world_axes = palm_rotation @ axes
        np.testing.assert_allclose(world_axes[:, 2], direction, atol=1e-10)
        np.testing.assert_allclose(world_axes[:, 0], width_axis, atol=1e-10)
        positions.append(palm.xpos + palm_rotation @ (np.array([p.x, p.y, p.z]) + offset))
        np.testing.assert_allclose(positions[-1], position, atol=1e-10)
        print(f'{frame}: quaternion norm {np.linalg.norm(quat):.6f}, '
              f'+Z in grasping frame {axes[:, 2].round(4)}, insertion dot {world_axes[:, 2] @ direction:.6f}')
    distance = np.linalg.norm(positions[1] - positions[0])
    print(f'Initial slot-to-tip distance {distance:.4f} m')
    grasp_points = [data.body(palm).xpos + data.body(palm).xmat.reshape(3, 3) @ offset
                    for palm, offset in zip(HANDS, GRASPING_OFFSETS)]
    distance = np.linalg.norm(grasp_points[1] - grasp_points[0])
    threshold = 'below' if distance < 0.53 else 'at or above'
    print(f'Initial grasping-frame distance {distance:.4f} m ({threshold} 0.53 m)')


def send_hand_target(bridge, hand, closure, now):
    angles = slice(hand * 7, (hand + 1) * 7)
    motors = [MotorCmd_(mode=1, q=start + closure * (end - start), dq=0., tau=0.,
                        kp=GRASP_KP, kd=GRASP_KD, reserve=0)
              for start, end in zip(HAND_ANGLES[angles], GRASP_ANGLES[angles])]
    command = HandCmd_(motor_cmd=motors, reserve=[0] * 4)
    bridge.hands[hand].receive_command(type(command).deserialize(command.serialize()), now=now)


def check_capture(tie):
    data = mj.MjData(tie.model)
    tie.place_standing(data)
    assist = tie.assist
    finger_qpos = assist.finger_qpos[0]
    open_pose = assist.open_pose[0]
    travel = np.array(GRASP_ANGLES[:7]) - open_pose
    midpoint = (assist.min_closure + assist.release_closure) / 2
    data.qpos[finger_qpos] = open_pose + midpoint * travel
    assist.update(data)
    assert tie.assist_state(data) == (True, True)
    data.qpos[finger_qpos] = open_pose
    assist.update(data)
    assert tie.assist_state(data) == (False, True)
    data.qpos[finger_qpos] = open_pose + midpoint * travel
    assist.update(data)
    assert tie.assist_state(data) == (False, True)

    data.qpos[finger_qpos] = open_pose + travel
    head_position = data.joint('brida_free').qpos[:3]
    origin = head_position.copy()
    palm_rotation = data.body(HANDS[0]).xmat.reshape(3, 3).copy()
    for offset in ([0., 0., 0.017], [0.013, 0.013, 0.]):
        # Within the distance bound but outside the box, then vice versa.
        head_position[:] = origin + palm_rotation @ offset
        assist.update(data)
        assert tie.assist_state(data) == (False, True)
    head_position[:] = origin + palm_rotation @ [0.003, -0.002, 0.004]
    qpos = data.qpos.copy()
    qvel = data.qvel.copy()
    assist.update(data)
    assert tie.assist_state(data) == (True, True)
    np.testing.assert_array_equal(data.qpos, qpos)
    np.testing.assert_array_equal(data.qvel, qvel)
    mj.mj_forward(tie.model, data)
    left_rows = data.efc_id[:data.ne] == assist.welds[0]
    assert left_rows.sum() == 6
    np.testing.assert_allclose(data.efc_pos[:data.ne][left_rows], 0., atol=1e-10)
    tie.place_standing(data)
    assert tie.assist_state(data) == (True, True)
    print('Capture box, distance, closure hysteresis, current-pose weld and reset verified')


def head_height(data):
    pelvis = data.body('pelvis')
    return pelvis.xmat.reshape(3, 3)[:, 2] @ (data.site(HEAD).xpos - pelvis.xpos)


def run(tie, trial, duration):
    from run_sim_ai_g1 import HolosomaLocomotion, quaternion_to_gravity

    model = tie.model
    data = mj.MjData(model)
    tie.place_standing(data)
    initial = relative_positions(data)
    physics_step = None if tie.assist is None else tie.assist.step
    bridge = UnitreeSdk2Bridge(model, data, grasp=True, grasp_preload=tie.grasp_preload,
                               physics_step=physics_step, dds=False)
    assert not bridge.step_simulation(wait_for_low_cmd=True)
    policy = HolosomaLocomotion(str(POLICY_DIR / 'fastsac_g1_29dof.onnx'))
    peak_drift = np.zeros(2)
    dropped = np.zeros(2, dtype=bool)
    velocity_squares = np.zeros(2)
    released = False
    lost_other_hand = False
    release_height = None
    height = data.qpos[2]
    finite = True
    opening_hands = (0, 1) if trial == ASSIST_ONLY_TRIAL else (
        (RELEASE_HAND[trial],) if trial in RELEASE_HAND else ())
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
                    # Repeat the original six-second replay after settling.
                    elapsed = (now - 2) % 6
                    phase = elapsed * (2 * np.pi / 3)
                    ramp = min(1., elapsed / 0.5, (6 - elapsed) / 0.5)
                    target[MOTION_JOINTS] += 0.25 * np.sin(phase) * (1 - np.cos(np.pi * ramp)) / 2
            command = unitree_hg_msg_dds__LowCmd_()
            for motor, position, kp, kd in zip(command.motor_cmd, target, KP, KD):
                motor.mode, motor.q, motor.kp, motor.kd = 1, float(position), float(kp), float(kd)
            bridge.LowCmdHandler(type(command).deserialize(command.serialize()))
        if opening_hands and now >= OPEN_AT and step % round(0.05 / dt) == 0:
            closure = max(0., 1 - (now - OPEN_AT))
            if trial == 'reclose-right':
                # Release the pinch briefly while the strip is still in reach,
                # then replay RT at the same rate as the GCS.
                if tie.assist is None:
                    opening = min(0.15, now - OPEN_AT, max(0., RECLOSE_AT - now))
                    closure = 1 - opening
                else:
                    closure = 1. if released else max(0., 1 - 0.4 * (now - OPEN_AT))
            for hand in opening_hands:
                send_hand_target(bridge, hand, closure, now)
        bridge.step_simulation(wait_for_low_cmd=True, now=now)
        finite = all(np.isfinite(v).all() for v in (data.qpos, data.qvel, data.qacc))
        if not finite:
            break
        mj.mj_kinematics(model, data)
        velocity = data.qvel[tie.motor_dofs[29:]].reshape(2, 7)
        velocity_squares += np.mean(velocity**2, axis=1)
        peak_drift = np.maximum(peak_drift, np.linalg.norm(relative_positions(data) - initial, axis=1))
        if tie.assist is not None and trial in RELEASE_HAND:
            hand = RELEASE_HAND[trial]
            state = tie.assist_state(data)
            lost_other_hand |= not state[1 - hand]
            if not state[hand] and not released:
                release_height = data.site((HEAD, STRIP_GRIP)[hand]).xpos[2]
                print(f'  Hand {hand} released at {now:.3f} s', flush=True)
            released |= not state[hand]
        elif trial == 'reclose-right' and OPEN_AT < now <= RECLOSE_AT:
            released |= not pinching(pad_contacts(model, data), 'right')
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
    rms = np.sqrt(velocity_squares / (step + 1))
    print(f'  Finger velocity RMS left/right {rms[0]:.4f}/{rms[1]:.4f} rad/s')
    healthy = finite and warnings == 0 and height >= 0.74
    if trial == ASSIST_ONLY_TRIAL:
        floor = data.site(HEAD).xpos[2]
        print(f'  Both released {tie.assist_state(data) == (False, False)}, '
              f'head at {floor:.3f} m above floor')
        return healthy and tie.assist_state(data) == (False, False) and floor < 0.05
    if trial in RELEASE_HAND:
        if tie.assist is not None:
            hand = RELEASE_HAND[trial]
            engaged = tie.assist_state(data)[hand]
            print(f'  Released {released}, engaged at end {engaged}, opposite released {lost_other_hand}')
            held = not lost_other_hand and not dropped[1 - hand] and peak_drift[1 - hand] < 0.005
            if trial == 'reclose-right':
                return healthy and released and held and engaged
            final_z = data.site((HEAD, STRIP_GRIP)[hand]).xpos[2]
            fall = 0. if release_height is None else release_height - final_z
            print(f'  Released feature drop {fall * 1000:.2f} mm, closure {tie.assist.closures(data)[hand]:.3f}')
            return (healthy and released and held and not engaged and fall > 0.005
                    and tie.assist.closures(data)[hand] < 0.1)
        contacts = pad_contacts(model, data)
        if trial == 'reclose-right':
            recaptured = pinching(contacts, 'right')
            print(f'  Right pinch released {released}, recaptured {recaptured}')
            return healthy and released and recaptured and max(peak_drift) < 0.01
        hand = RELEASE_HAND[trial]
        side, holding_side = ('left', 'right') if hand == 0 else ('right', 'left')
        angles = slice(hand * 7, (hand + 1) * 7)
        open_error = max(abs(data.qpos[tie.motor_qpos[29:][angles]] - HAND_ANGLES[angles]))
        still_pinched = pinching(contacts, holding_side)
        print(f'  {side.capitalize()} open-pose error {open_error:.3f} rad, '
              f'{holding_side} still pinched {still_pinched}')
        return (healthy and open_error < 0.1 and not pinching(contacts, side)
                and still_pinched and peak_drift[1 - hand] < 0.01)
    data.qpos[:2] += [0.2, -0.3]
    xy = data.qpos[:2].copy()
    data.eq_active[:] = False
    tie.place_standing(data)
    assert np.array_equal(data.qpos[:2], xy)
    assert tie.assist_state(data) == (tie.assist is not None,) * 2
    np.testing.assert_allclose(relative_positions(data), initial, atol=1e-8)
    drift_limit = 0.002 if tie.assist is not None else 0.01
    return healthy and not dropped.any() and max(peak_drift) < drift_limit and max(rms) < 0.05


def check_fixed_grasp():
    """The software-fixed grasp (pelvis welded): head axes, no slip under a 100 N pull."""
    from zip_tie import GRASPING_OFFSETS, HEAD_INSERTION

    tie = ZipTie(Path(__file__).with_name(ROBOT_SCENE), SIMULATE_DT, hang=True, fixed=True)
    model, data = tie.model, mj.MjData(tie.model)
    tie.place_standing(data)
    left, right = (data.body(name) for name in HANDS)
    site = data.site(HEAD_INSERTION)
    rotation = left.xmat.reshape(3, 3).T @ site.xmat.reshape(3, 3)
    error = np.degrees(np.arccos(np.clip((np.trace(rotation @ np.diag([-1., 1, -1])) - 1) / 2, -1, 1)))
    offset = left.xmat.reshape(3, 3).T @ (site.xpos - left.xpos) - GRASPING_OFFSETS[0]
    print(f'Head insertion vs left grasping frame y180: {error:.3f} deg, {np.linalg.norm(offset) * 1e3:.3f} mm')
    points = [body.xpos + body.xmat.reshape(3, 3) @ offset
              for body, offset in zip((left, right), GRASPING_OFFSETS)]
    toward = (points[1] - points[0]) / np.linalg.norm(points[1] - points[0])
    aims = [np.degrees(np.arccos(np.clip(axis @ direction, -1, 1))) for axis, direction in (
        (site.xmat.reshape(3, 3)[:, 2], toward),
        (-data.site(TIP).xmat.reshape(3, 3)[:, 2], right.xmat.reshape(3, 3)[:, 2]))]
    print(f'Head insertion +Z at the right grasping point: {aims[0]:.2f} deg; '
          f'strip direction to the tip vs right grasping frame +Z: {aims[1]:.2f} deg')
    target = np.array(STANDING_ANGLES + GRASP_ANGLES)
    gains = np.full(len(target), 200.)
    gains[len(STANDING_ANGLES):] = GRASP_KP
    damping = np.full(len(target), 5.)
    damping[len(STANDING_ANGLES):] = GRASP_KD
    chord = right.xpos - left.xpos
    chord /= np.linalg.norm(chord)
    references = relative_positions(data)
    slip = 0.
    for step in range(6000):
        data.xfrc_applied[right.id, :3] = chord * 100. * step / 6000
        data.ctrl[:] = (gains * (target - data.qpos[tie.motor_qpos])
                        - damping * data.qvel[tie.motor_dofs])
        tie.assist.step(model, data)
        slip = max(slip, np.abs(relative_positions(data) - references).max())
    print(f'Maximum slip under a 100 N pull: {slip * 1e3:.2f} mm, welds {tie.assist_state(data)}')
    if error > 0.5 or max(aims) > 1. or np.linalg.norm(offset) > 1e-3 or slip > 0.01 or tie.assist_state(data) != (True, True):
        raise SystemExit('Fixed zip tie grasp check failed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixed', action='store_true',
                        help='Check the software-fixed grasp instead of the finger grip.')
    parser.add_argument('--grasp-assist', action='store_true')
    parser.add_argument('--standing-seconds', type=int, default=20)
    parser.add_argument('--trial', choices=(*HOLD_TRIALS, *RELEASE_HAND, ASSIST_ONLY_TRIAL))
    args = parser.parse_args()
    if args.fixed:
        check_fixed_grasp()
        return
    if args.standing_seconds < 8:
        parser.error('--standing-seconds must be at least 8')
    if args.trial == ASSIST_ONLY_TRIAL and not args.grasp_assist:
        parser.error('release-both requires --grasp-assist')
    sys.path.insert(0, str(POLICY_DIR))
    tie = ZipTie(Path(__file__).with_name(ROBOT_SCENE), SIMULATE_DT, args.grasp_assist)
    assert tie.model.neq == (2 if args.grasp_assist else 0)
    print(f'Grasp assist {"on" if args.grasp_assist else "off"}')
    contact_ok = initial_pad_contacts(tie)
    print_geometry(tie)
    check_brida_geometry(tie)
    if tie.assist is not None:
        check_capture(tie)
    trials = [args.trial] if args.trial else list(HOLD_TRIALS)
    if not args.trial:
        trials.extend(RELEASE_HAND)
        if tie.assist is not None:
            trials.append(ASSIST_ONLY_TRIAL)
    durations = dict.fromkeys(trials, 20)
    durations['standing'] = args.standing_seconds
    results = [run(tie, trial, durations[trial]) for trial in trials]
    if not contact_ok or not all(results):
        raise SystemExit('Zip tie grasp check failed')


if __name__ == '__main__':
    main()
