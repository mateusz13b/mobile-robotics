"""The robot for MuJoCo, built from the URDF. The URDF stays the only source of the robot."""

import io
import urllib.request
import xml.etree.ElementTree as ElementTree
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).parent / 'go2'
URDF = HERE / 'go2.urdf'
MESHES = HERE / 'meshes'
MESH_URL = ('https://raw.githubusercontent.com/unitreerobotics/unitree_ros/'
            'aba18f45d1bc4398b9e78293c63f4e2e6c520b71/robots/go2_description/dae/')

LEGS = ('FL', 'FR', 'RL', 'RR')
JOINTS = tuple(f'{leg}_{part}_joint' for leg in LEGS for part in ('hip', 'thigh', 'calf'))
# Hip, thigh, calf: the hind thighs lean further back, which keeps the robot level.
STANDING = np.array([0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5])
STANDING_HEIGHT = 0.34

TIME_STEP = 0.004
# Not in the URDF; taken from the Go2 of MuJoCo Menagerie.
ARMATURE = 0.01
FRICTION_LOSS = 0.2


@lru_cache
def limits():
    """The limits of the twelve joints as the URDF gives them, in the order of JOINTS."""
    joints = {joint.get('name'): joint.find('limit')
              for joint in ElementTree.parse(URDF).getroot().iter('joint')}
    names = ('lower', 'upper', 'effort', 'velocity')
    return {name: np.array([float(joints[joint].get(name)) for joint in JOINTS])
            for name in names}


def fetch_meshes():
    """Download the looks of the robot and turn them from DAE into OBJ, which MuJoCo reads."""
    import trimesh

    MESHES.mkdir(exist_ok=True)
    for name in sorted({Path(mesh.get('filename')).stem
                        for mesh in ElementTree.parse(URDF).getroot().iter('mesh')}):
        with urllib.request.urlopen(f'{MESH_URL}{name}.dae') as answer:
            mesh = trimesh.load(io.BytesIO(answer.read()), file_type='dae', force='mesh')
        mesh.merge_vertices(merge_tex=True, merge_norm=True)
        bare = trimesh.Trimesh(mesh.vertices, mesh.faces)
        bare.export(MESHES / f'{name}.obj', include_normals=False)
        print(name, len(bare.faces), 'triangles')


def _urdf(looks):
    root = ElementTree.parse(URDF).getroot()
    assets = {}
    for link in root.iter('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            for material in visual.findall('material'):
                visual.remove(material)
            if not looks:
                link.remove(visual)
                continue
            name = f'{Path(mesh.get("filename")).stem}.obj'
            mesh.set('filename', name)
            assets[name] = (MESHES / name).read_bytes()
    settings = ElementTree.SubElement(root, 'mujoco')
    ElementTree.SubElement(settings, 'compiler', fusestatic='false', strippath='false',
                           discardvisual='false')
    return ElementTree.tostring(root, encoding='unicode'), assets


def build(terrain=None, looks=False):
    """Build the robot on a terrain, or on a plane. `looks` needs fetch_meshes() once before."""
    text, assets = _urdf(looks)
    spec = mujoco.MjSpec.from_string(text, assets=assets)
    spec.modelname = 'sure_footed'
    spec.compiler.fusestatic = True
    spec.option.timestep = TIME_STEP
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    # Without these two the feet of a standing robot creep slowly over the ground.
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10

    base = spec.body('base')
    base.pos = [0, 0, STANDING_HEIGHT]
    base.add_freejoint(name='base')

    for body in spec.bodies:
        for geom in body.geoms:
            # Mass comes from the URDF only; MuJoCo would invent some for links without it.
            geom.density = 0
            if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
                geom.contype = geom.conaffinity = 0
                geom.group = 2
                geom.rgba = [0.75, 0.77, 0.82, 1] if 'calf' not in body.name else [.2, .2, .22, 1]
            else:
                # The robot touches the ground and not itself.
                geom.contype, geom.conaffinity = 1, 0
                geom.group = 3 if looks else 0

    for leg in LEGS:
        foot = spec.body(f'{leg}_foot')
        ball = next(g for g in foot.geoms if g.type == mujoco.mjtGeom.mjGEOM_SPHERE)
        ball.name = f'{leg}_foot'
        # The friction of a contact is that of the foot, so that the ground can vary by place.
        ball.priority = 1
        foot.add_site(name=f'{leg}_foot', pos=ball.pos, size=[0.03, 0.03, 0.03], group=4)
        spec.add_sensor(name=f'{leg}_force', type=mujoco.mjtSensor.mjSENS_TOUCH,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname=f'{leg}_foot')

    for name, effort in zip(JOINTS, limits()['effort']):
        joint = spec.joint(name)
        joint.armature = ARMATURE
        joint.frictionloss = FRICTION_LOSS
        motor = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        motor.set_to_motor()
        motor.ctrllimited = motor.forcelimited = True
        motor.ctrlrange = motor.forcerange = [-effort, effort]

    if terrain is None:
        spec.worldbody.add_geom(name='ground', type=mujoco.mjtGeom.mjGEOM_PLANE,
                                size=[20, 20, 0.1], contype=0, conaffinity=1,
                                rgba=[0.55, 0.58, 0.55, 1])
    else:
        terrain.add_to(spec)
    spec.worldbody.add_light(pos=[0, 0, 6], dir=[0.3, 0.2, -1],
                             type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720

    model = spec.compile()
    assert tuple(model.joint(i).name for i in range(1, model.njnt)) == JOINTS
    return model


def standing(model):
    """The state of the robot standing at the origin."""
    data = mujoco.MjData(model)
    data.qpos[:7] = [0, 0, STANDING_HEIGHT, 1, 0, 0, 0]
    data.qpos[7:] = STANDING
    return data


if __name__ == '__main__':
    fetch_meshes()
