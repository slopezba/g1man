"""Runtime assembly and reset of the bimanually grasped zip tie."""

import json
import math
import os
from pathlib import Path

import mujoco as mj
import numpy as np

if __package__:
    from .standing_pose import GRASP_ANGLES, HAND_ANGLES, HAND_JOINT_NAMES, STANDING_ANGLES
else:
    from standing_pose import GRASP_ANGLES, HAND_ANGLES, HAND_JOINT_NAMES, STANDING_ANGLES

HEAD = 'brida_head'
HEAD_INSERTION = 'brida_head_insertion'
TIP = 'brida_tip'
GRASP_FROM_TIP = 0.15  # m measured along the undeformed strip
HANDS = ('left_hand_palm_link', 'right_hand_palm_link')
# Fixed TPIK frames, matching g1_collision_frames.xacro. HAND_OFFSETS below
# remain palm-relative because the physical grasp and weld use MuJoCo palm bodies.
GRASPING_FRAMES = ('left_grasping_frame', 'right_grasping_frame')
GRASPING_OFFSETS = ((0.131408, -0.051200, -0.005638),
                    (0.101430, 0.043836, 0.002559))
# Support center in the left palm and strip grip in the right palm, in metres.
HAND_OFFSETS = ((0.131019, -0.049735, 0.007376),
                (0.08992915, 0.03623357, 0.01669962))
ARC_ROLL = -0.17310784
# Capsule endpoints in distal link frames, in metres and in thumb/middle/index order.
GRASP_PADS = (
    (
        ((0.00199542, -0.04861369, -0.00032895), (0.00219761, -0.04704097, -0.00010133)),
        ((0.04183916, -0.00061438, 0.01214100), (0.04224546, -0.00039935, 0.00789165)),
        ((0.03389359, 0.00886388, -0.02574819), (0.03726819, 0.00568340, -0.01683514)),
    ),
    (
        ((0.00268207, 0.05620567, 0.00023022), (-0.00220126, 0.05664327, -0.00322834)),
        ((0.04091687, 0.00202614, 0.02733938), (0.04398843, -0.00221539, 0.02441107)),
        ((0.04504545, 0.01411320, -0.02222067), (0.04088858, 0.01729838, -0.01929236)),
    ),
)
PAD_LINKS = ('thumb_2', 'middle_1', 'index_1')
HEAD_GRIP = 'brida_head_grip'
STRIP_GRIP = 'brida_grip'
GRASP_SITES = (('brida_left_hand', HEAD_GRIP), ('brida_right_hand', STRIP_GRIP))
# Nominal normal preload on the strip, split between the opposing pads.
STRIP_PRELOAD = 6.0  # N on each side of the strip
GRASP_JOINT_DAMPING = 0.63  # N m s/rad
CAPTURE_HALF_EXTENTS = ((0.016, 0.018, 0.013), (0.020, 0.014, 0.010))  # m
ASSIST_MAX_DISTANCE = 0.018  # m from the nominal feature position
ASSIST_MIN_CLOSURE = 0.65
ASSIST_RELEASE_CLOSURE = 0.60
ASSIST_INITIAL_GRASP = True
ASSIST_MAX_FORCE = 100.0  # N at each grasp anchor
ASSIST_MAX_TORQUE = 2.0  # N m at each grasp anchor
WELD_TORQUE_SCALE = 0.04  # m
# Direct MuJoCo solref stiffness and damping for the 5 ms implicit step.
WELD_SOLREF = (-25000., -275.)


def asset_directory():
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

        try:
            installed = Path(get_package_share_directory('cirtesub_stonefish'))
            directory = installed / 'data/zip_tie/articulated_24'
            if (directory / 'asset.json').is_file():
                return directory
        except PackageNotFoundError:
            pass
    except ImportError:
        pass
    source = os.environ.get('G1_ZIP_TIE_ASSET_DIR')
    if source and (Path(source) / 'asset.json').is_file():
        return Path(source).resolve()
    raise FileNotFoundError('Install the cirtesub_stonefish zip tie assets or set '
                            'G1_ZIP_TIE_ASSET_DIR to the articulated_24 directory')


def motor_addresses(model):
    joints = model.actuator_trnid[:, 0]
    return model.jnt_qposadr[joints], model.jnt_dofadr[joints]


def quaternion(rotation):
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, rotation.ravel())
    return quat


def unit(vector):
    return vector / np.linalg.norm(vector)


def initial_shape(left, right, root_offset, lengths, count):
    """Fit a planar circular arc through the two grasp points."""
    chord = unit(right - left)
    soft_axis = unit(np.cross(chord, [0, 0, -1]))
    soft_axis = math.cos(ARC_ROLL) * soft_axis + math.sin(ARC_ROLL) * np.cross(chord, soft_axis)
    head_frame = np.column_stack((soft_axis, np.cross(-chord, soft_axis), -chord))
    indices = np.arange(len(lengths))
    for _ in range(40):
        root = left + head_frame @ root_offset
        direction = unit(right - root)
        distance = np.linalg.norm(right - root)
        down = np.cross(soft_axis, direction)
        if distance > lengths.sum():
            raise ValueError('Standing hand spacing exceeds zip tie reach')

        low, high = 0., 2 * math.pi / len(lengths)
        for _ in range(45):
            turn = (low + high) / 2
            chord_sum = np.dot(lengths, np.exp(1j * indices * turn))
            if abs(chord_sum) > distance:
                low = turn
            else:
                high = turn

        # Center the arc using the partial link at the grip. Align the
        # head with the emerging strip to avoid preloading the first hinge.
        start = np.angle(chord_sum)
        outgoing = math.cos(start) * direction + math.sin(start) * down
        head_to_first = math.atan2(np.dot(outgoing, head_frame[:, 1]),
                                   -np.dot(outgoing, head_frame[:, 2]))
        if abs(head_to_first) < 1e-12:
            break
        head_frame = np.column_stack((soft_axis, np.cross(-outgoing, soft_axis), -outgoing))
    else:
        raise ValueError('Could not fit the standing zip tie arc')

    angles = np.zeros(count)
    angles[0] = head_to_first
    angles[1:len(lengths)] = -turn
    return head_frame, angles


def add_meshes(spec, body, directory, piece, entry, origin, color):
    offset = np.array(entry['origin']) - origin
    for kind in ('physical', 'visual'):
        physical = kind == 'physical'
        name = f'{piece}_{kind}'
        spec.add_mesh(name=name, file=str(directory / entry[kind]))
        # MuJoCo composes its mesh recentering transform with this asset offset.
        body.add_geom(
            name=name, type=mj.mjtGeom.mjGEOM_MESH, meshname=name, pos=offset,
            density=1140 if physical else 0, rgba=(*color, 0 if physical else 1),
            contype=2 if physical else 0, conaffinity=2 if physical else 0,
            group=3 if physical else 2, condim=6,
            friction=[1.5, 0.008, 0.0005], solref=[0.01, 1],
            solimp=[0.9, 0.98, 0.001, 0.5, 2], margin=0, gap=0,
        )


class GraspAssist:
    def __init__(self, model, finger_qpos, min_closure, release_closure, max_distance, initial_grasp):
        if not 0 < release_closure < min_closure <= 1:
            raise ValueError('Require 0 < release_closure < min_closure <= 1')
        if not math.isfinite(max_distance) or max_distance <= 0:
            raise ValueError('Require a finite, positive max_distance')
        self.model = model
        self.min_closure = min_closure
        self.release_closure = release_closure
        self.max_distance = max_distance
        self.initial_grasp = initial_grasp
        self.welds = [model.equality(f'brida_{side}_weld').id for side in ('left', 'right')]
        self.features = [model.site(name).id for name in (HEAD, STRIP_GRIP)]
        self.finger_qpos = finger_qpos.reshape(2, 7)
        self.open_pose = np.array(HAND_ANGLES).reshape(2, 7)
        travel = np.array(GRASP_ANGLES).reshape(2, 7) - self.open_pose
        self.closure_projection = travel / np.sum(travel**2, axis=1, keepdims=True)

    def closures(self, data):
        return np.clip(np.sum((data.qpos[self.finger_qpos] - self.open_pose)
                              * self.closure_projection, axis=1), 0, 1)

    def engage(self, data, hand):
        weld = self.welds[hand]
        palm = data.body(self.model.eq_obj1id[weld])
        part = data.body(self.model.eq_obj2id[weld])
        feature = self.features[hand]
        palm_inverse = palm.xmat.reshape(3, 3).T
        # Body weld data stores the feature anchor in body2 then body1,
        # followed by the rotation from body1 to body2 (MuJoCo wxyz).
        self.model.eq_data[weld, :3] = self.model.site_pos[feature]
        self.model.eq_data[weld, 3:6] = palm_inverse @ (data.site_xpos[feature] - palm.xpos)
        self.model.eq_data[weld, 6:10] = quaternion(palm_inverse @ part.xmat.reshape(3, 3))
        data.eq_active[weld] = True

    def update(self, data):
        closure = self.closures(data)
        for hand, weld in enumerate(self.welds):
            if data.eq_active[weld] and closure[hand] < self.release_closure:
                data.eq_active[weld] = False
        candidates = [i for i, weld in enumerate(self.welds)
                      if not data.eq_active[weld] and closure[i] >= self.min_closure]
        if candidates:
            mj.mj_kinematics(self.model, data)
        for hand in candidates:
            palm = data.body(HANDS[hand])
            feature = data.site_xpos[self.features[hand]]
            offset = palm.xmat.reshape(3, 3).T @ (feature - palm.xpos) - HAND_OFFSETS[hand]
            if (np.all(np.abs(offset) <= CAPTURE_HALF_EXTENTS[hand])
                    and np.linalg.norm(offset) <= self.max_distance):
                self.engage(data, hand)

    def step(self, model, data):
        self.update(data)
        engaged = data.eq_active[self.welds]
        if not engaged.any():
            mj.mj_step(model, data)
            return

        # MuJoCo equalities have no force range. Solve normally, then replace
        # any saturated weld with its capped J^T wrench for this step only.
        original_force = data.qfrc_applied.copy()
        try:
            mj.mj_checkPos(model, data)
            mj.mj_checkVel(model, data)
            mj.mj_forward(model, data)
            while True:
                capped = np.zeros(data.nefc)
                saturated = []
                # The last three weld rows have a quaternion Jacobian whose
                # norm is at most torque_scale / 2 times the angular Jacobian.
                for weld in self.welds:
                    rows = np.flatnonzero(data.efc_id[:data.ne] == weld)
                    if not rows.size:
                        continue
                    force, torque = np.split(data.efc_force[rows], 2)
                    scale = max(1., np.linalg.norm(force) / ASSIST_MAX_FORCE,
                                np.linalg.norm(torque) * WELD_TORQUE_SCALE / (2 * ASSIST_MAX_TORQUE))
                    if scale > 1:
                        capped[rows] = data.efc_force[rows] / scale
                        saturated.append(weld)
                if not saturated:
                    break
                generalized_force = np.empty(model.nv)
                mj.mj_mulJacTVec(model, data, generalized_force, capped)
                data.qfrc_applied[:] += generalized_force
                data.eq_active[saturated] = False
                mj.mj_forward(model, data)
            mj.mj_checkAcc(model, data)
            # The zip-tie model uses implicitfast, as in mj_step.
            mj.mj_implicit(model, data)
        finally:
            data.qfrc_applied[:] = original_force
            data.eq_active[self.welds] = engaged


class FixedGrasp(GraspAssist):
    """Both hands hold the tie rigidly by software: the welds never release.

    The relative pose of each hand and its tie part is captured when the tie is
    placed, so the fingers and pads play no role (no pads exist in this mode).
    """

    def __init__(self, model):
        self.model = model
        self.initial_grasp = True
        self.welds = [model.equality(f'brida_{side}_weld').id for side in ('left', 'right')]
        self.features = [model.site(name).id for name in (HEAD, STRIP_GRIP)]

    def update(self, data):
        data.eq_active[self.welds] = True

    def step(self, model, data):
        self.update(data)
        mj.mj_step(model, data)


class ZipTie:
    def __init__(self, scene_path, timestep, grasp_assist=False, *,
                 min_closure=ASSIST_MIN_CLOSURE, release_closure=ASSIST_RELEASE_CLOSURE,
                 max_distance=ASSIST_MAX_DISTANCE, initial_grasp=ASSIST_INITIAL_GRASP,
                 hang=False, fixed=False):
        directory = asset_directory()
        asset = json.loads((directory / 'asset.json').read_text())
        segments = asset['segments']
        length = asset['length'] / len(segments)
        grip_distance = asset['length'] - GRASP_FROM_TIP
        grip_index = int(grip_distance / length)
        grip_offset = grip_distance - grip_index * length
        head_origin = np.array(asset['support']['origin'])
        root_offset = np.array(asset['root']) - head_origin
        self.head_grip_offset = np.array(asset['head']['origin']) - head_origin

        spec = mj.MjSpec.from_file(str(scene_path))
        spec.option.timestep = timestep
        spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        for geom in spec.geoms:
            # Keep tie collisions on a separate mask from robot self-collision.
            body = geom.parent
            while body.name not in ('world', 'pelvis'):
                body = body.parent
            if body.name == 'world' and geom.conaffinity:
                geom.conaffinity |= 2
        for name in HAND_JOINT_NAMES:
            spec.joint(name).damping[0] = GRASP_JOINT_DAMPING
        # Coupled friction models both sliding and twisting on the strip.
        spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
        spec.option.noslip_iterations = 25
        pad_friction = ([1.6, 0.008, 0.0005], [2.0, 0.16, 0.012])
        for side, pads, friction in zip(('left', 'right'), () if fixed else GRASP_PADS, pad_friction):
            for finger, (center, anchor) in zip(PAD_LINKS, pads):
                body = spec.body(f'{side}_hand_{finger}_link')
                body.add_geom(
                    name=f'{side}_{finger}_grasp_pad', type=mj.mjtGeom.mjGEOM_CAPSULE,
                    fromto=[*center, *anchor], size=[0.009, 0, 0], mass=0,
                    contype=0, conaffinity=2, group=3, rgba=[0, 0, 0, 0],
                    friction=friction, condim=6, margin=0, gap=0,
                    solref=[0.01, 1], solimp=[0.9, 0.98, 0.001, 0.5, 2],
                )

        head = spec.worldbody.add_body(name=HEAD)
        head.add_freejoint(name='brida_free')
        head.add_site(name=HEAD, rgba=[0, 0, 0, 0])
        head.add_site(name=HEAD_GRIP, pos=self.head_grip_offset, rgba=[0, 0, 0, 0])
        # Girona500's slot is 5.1 mm above the white buckle origin in asset Z.
        # Its +90 deg about asset X puts insertion +Z along asset -Y.
        half_sqrt = math.sqrt(0.5)
        head.add_site(name=HEAD_INSERTION, pos=self.head_grip_offset + [0, 0, 0.0051],
                      quat=[half_sqrt, half_sqrt, 0, 0], rgba=[0, 0, 0, 0])
        # Stonefish's rigid compound includes the red support and the portion
        # of the white tie above the first flexible joint.
        add_meshes(spec, head, directory, HEAD, asset['support'], head_origin, (1, 0, 0))
        white = (0.9176, 0.9176, 0.9176)
        add_meshes(spec, head, directory, 'brida_rigid_strip', asset['head'], head_origin, white)

        width, thickness = asset['width'], asset['thickness']
        young, poisson = 1.5 * 1e9, 0.4
        shear = young / (2 * (1 + poisson))
        ratio = thickness / width
        torsion = width * thickness**3 * (1 / 3 - 0.21 * ratio * (1 - ratio**4 / 12))
        stiffnesses = (
            10 * young * width * thickness**3 / (12 * length),
            young * thickness * width**3 / (12 * length),
            shear * torsion / length,
        )
        parent = head
        previous = head_origin
        self.segment_names = []
        # Dissipate spring recoil when one hand releases the loaded strip.
        damping_scale = 8
        for index, entry in enumerate(segments):
            name = f'brida_strip_{index:02}'
            self.segment_names.append(name)
            joint = np.array(entry['joint'])
            body = parent.add_body(name=name, pos=joint - previous)
            for axis_index, (axis, stiffness) in enumerate(zip(np.eye(3), stiffnesses)):
                body.add_joint(
                    name=f'{name}_{axis_index}', type=mj.mjtJoint.mjJNT_HINGE,
                    axis=axis, stiffness=stiffness, damping=damping_scale * timestep * stiffness,
                    armature=5e-5,
                )
            add_meshes(spec, body, directory, name, entry, joint, white)
            if index == grip_index:
                body.add_site(name=STRIP_GRIP, pos=[0, 0, -grip_offset], rgba=[0, 0, 0, 0])
            if index == len(segments) - 1:
                body.add_site(name=TIP, pos=[0, 0, -length], rgba=[0, 0, 0, 0])
            parent, previous = body, joint

        # Derive the local hand-site orientations at the fitted standing pose.
        model = spec.compile()
        data = mj.MjData(model)
        data.qpos[motor_addresses(model)[0]] = STANDING_ANGLES + GRASP_ANGLES
        mj.mj_forward(model, data)
        palms = [data.body(name) for name in HANDS]
        left, right = [palm.xpos + palm.xmat.reshape(3, 3) @ offset
                       for palm, offset in zip(palms, HAND_OFFSETS)]
        rotation, self.angles = initial_shape(
            left, right, root_offset, np.array([length] * grip_index + [grip_offset]), len(segments),
        )
        data.joint('brida_free').qpos[:] = [*left, *quaternion(rotation)]
        for name, angle in zip(self.segment_names, self.angles):
            joint = f'{name}_0'
            data.joint(joint).qpos[0] = angle
            # The loaded arc is the strip's rest shape. Contact preload is
            # supplied separately by the right fingers.
            spec.joint(joint).springref = angle
        mj.mj_forward(model, data)
        for palm, (hand_site, tie_site) in zip(palms, GRASP_SITES):
            attached = data.site(tie_site)
            palm_inverse = palm.xmat.reshape(3, 3).T
            offset = palm_inverse @ (attached.xpos - palm.xpos)
            orientation = palm_inverse @ attached.xmat.reshape(3, 3)
            spec.body(palm.name).add_site(name=hand_site, pos=offset, quat=quaternion(orientation),
                                          rgba=[0, 0, 0, 0])
        if grasp_assist or fixed:
            for side, palm, part in zip(('left', 'right'), HANDS, (HEAD, self.segment_names[grip_index])):
                spec.add_equality(name=f'brida_{side}_weld', type=mj.mjtEq.mjEQ_WELD,
                                  objtype=mj.mjtObj.mjOBJ_BODY, name1=palm, name2=part,
                                  active=False, solref=WELD_SOLREF,
                                  solimp=[0.999, 0.9999, 0.001, 0.5, 2],
                                  data=[0] * 6 + [1, 0, 0, 0, WELD_TORQUE_SCALE, 0])

        if hang:
            from hang import add_pelvis_weld

            add_pelvis_weld(spec)
        self.model = spec.compile()
        self.motor_qpos, self.motor_dofs = motor_addresses(self.model)
        self.assist = None
        self.grasp_preload = np.zeros(len(GRASP_ANGLES))
        data = mj.MjData(self.model)
        self.place_standing(data)
        if fixed:
            self.assist = FixedGrasp(self.model)
            return
        # Convert the right pad forces to joint torques at the fitted pinch.
        jacobian = np.empty((3, self.model.nv))
        finger_dofs = self.motor_dofs[len(STANDING_ANGLES):]
        for finger in PAD_LINKS:
            pad = self.model.geom(f'right_{finger}_grasp_pad')
            contact = min((c for c in data.contact if pad.id in c.geom), key=lambda c: c.dist)
            normal = contact.frame[:3] * (1 if pad.id == contact.geom[0] else -1)
            mj.mj_jac(self.model, data, jacobian, None, contact.pos, pad.bodyid.item())
            force = STRIP_PRELOAD if finger == 'thumb_2' else STRIP_PRELOAD / 2
            self.grasp_preload += force * (normal @ jacobian[:, finger_dofs])
        if grasp_assist:
            self.assist = GraspAssist(self.model, self.motor_qpos[len(STANDING_ANGLES):],
                                      min_closure, release_closure, max_distance, initial_grasp)

    def assist_state(self, data):
        return (False, False) if self.assist is None else tuple(data.eq_active[self.assist.welds])

    def place_standing(self, data):
        """Place the robot and fit both grasps, preserving the base XY position."""
        data.qpos[2:7] = self.model.qpos0[2:7]
        data.qpos[self.motor_qpos] = STANDING_ANGLES + GRASP_ANGLES
        data.qvel[:] = 0
        data.qacc_warmstart[:] = 0
        data.eq_active[:] = self.model.eq_active0
        mj.mj_kinematics(self.model, data)
        site = data.site(GRASP_SITES[0][0])
        rotation = site.xmat.reshape(3, 3)
        head_center = site.xpos - rotation @ self.head_grip_offset
        data.joint('brida_free').qpos[:] = [*head_center, *quaternion(rotation)]
        for name, angle in zip(self.segment_names, self.angles):
            data.joint(f'{name}_0').qpos[0] = angle
            for axis in (1, 2):
                data.joint(f'{name}_{axis}').qpos[0] = 0
        if self.assist is not None and self.assist.initial_grasp:
            mj.mj_kinematics(self.model, data)
            for hand in range(len(HANDS)):
                self.assist.engage(data, hand)
        mj.mj_forward(self.model, data)
