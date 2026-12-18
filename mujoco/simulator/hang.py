"""Hanging mode: the pelvis is welded to the world, as if from a rigid harness.

The free joint stays in the model so every qpos/qvel index used elsewhere is
unchanged; a weld constraint removes its six degrees of freedom.
"""
import mujoco as mj

PELVIS = 'pelvis'
WELD_NAME = 'hang_pelvis_weld'


def add_pelvis_weld(spec):
    pelvis = spec.body(PELVIS)
    spec.add_equality(
        name=WELD_NAME, type=mj.mjtEq.mjEQ_WELD, objtype=mj.mjtObj.mjOBJ_BODY,
        name1=PELVIS, name2='world', active=True,
        solref=[0.002, 1], solimp=[0.99, 0.999, 0.0005, 0.5, 2],
        data=[0, 0, 0, *(-p for p in pelvis.pos), 1, 0, 0, 0, 1, 0],
    )


def hung_model(scene_path):
    spec = mj.MjSpec.from_file(str(scene_path))
    add_pelvis_weld(spec)
    return spec.compile()
