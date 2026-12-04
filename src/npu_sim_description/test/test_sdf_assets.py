import os
import xml.etree.ElementTree as ET

import pytest


PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_DIR = os.path.join(PKG_DIR, 'models')
WORLDS_DIR = os.path.join(PKG_DIR, 'worlds')


def _parse(path):
    return ET.parse(path).getroot()


def test_course_world_parses_and_defines_course_elements():
    root = _parse(os.path.join(WORLDS_DIR, 'course_world.sdf'))
    assert root.tag == 'sdf'
    world = root.find('world')
    assert world is not None
    assert world.get('name') == 'course_world'

    plugin_files = [p.get('filename') for p in world.findall('plugin')]
    for required in ['gz-sim-physics-system', 'gz-sim-user-commands-system',
                     'gz-sim-scene-broadcaster-system', 'gz-sim-sensors-system',
                     'gz-sim-imu-system']:
        assert required in plugin_files

    includes = world.findall('include')
    ring = [i for i in includes if i.find('name') is not None
            and i.find('name').text == 'ring']
    assert len(ring) == 1, 'course_world must include exactly one ring model'
    assert ring[0].find('pose') is not None

    model_names = [m.get('name') for m in world.findall('model')]
    assert 'ground_plane' in model_names
    assert 'arena' in model_names
    assert sum(1 for n in model_names if n.startswith('obstacle_')) >= 1


def test_robot_model_structure():
    root = _parse(os.path.join(MODELS_DIR, 'robot', 'model.sdf'))
    model = root.find('model')
    assert model.get('name') == 'npu_robot'

    link_names = [l.get('name') for l in model.findall('link')]
    for required in ['base_link', 'left_wheel_link', 'right_wheel_link',
                     'caster_link', 'lidar_link']:
        assert required in link_names

    diff_drive = None
    for plugin in model.findall('plugin'):
        if plugin.get('filename') == 'gz-sim-diff-drive-system':
            diff_drive = plugin
    assert diff_drive is not None
    assert diff_drive.findtext('left_joint') == 'left_wheel_joint'
    assert diff_drive.findtext('right_joint') == 'right_wheel_joint'
    assert diff_drive.findtext('wheel_separation') is not None
    assert diff_drive.findtext('wheel_radius') is not None
    assert diff_drive.findtext('frame_id') == 'npu_robot/odom'
    assert diff_drive.findtext('child_frame_id') == 'npu_robot/base_link'

    lidar = None
    for link in model.findall('link'):
        if link.get('name') == 'lidar_link':
            lidar = link.find('sensor')
    assert lidar is not None
    assert lidar.get('type') == 'gpu_lidar'
    assert lidar.findtext('topic') == '/npu/robot/scan'

    marker_include = [i for i in model.findall('include')
                      if i.findtext('uri') == 'model://marker']
    assert len(marker_include) == 1
    assert marker_include[0].find('pose') is not None

    weld = [j for j in model.findall('joint')
            if j.get('type') == 'fixed'
            and j.findtext('child', '').startswith('marker::')]
    assert len(weld) == 1, 'marker must be rigidly welded to the robot'


def test_robot_has_symmetric_front_rear_casters():
    root = _parse(os.path.join(MODELS_DIR, 'robot', 'model.sdf'))
    model = root.find('model')
    links = {link.get('name'): link for link in model.findall('link')}
    joints = {joint.get('name'): joint for joint in model.findall('joint')}

    rear = links['caster_link']
    front = links['caster_front_link']
    assert sum(name.startswith('caster_') for name in links) == 2
    assert [float(value) for value in rear.findtext('pose').split()] == \
        pytest.approx([-0.055, 0.0, -0.0065, 0.0, 0.0, 0.0])
    assert [float(value) for value in front.findtext('pose').split()] == \
        pytest.approx([0.055, 0.0, -0.0065, 0.0, 0.0, 0.0])

    for element_name in ['inertial', 'collision', 'visual']:
        assert ET.tostring(rear.find(element_name)) == \
            ET.tostring(front.find(element_name))
    assert rear.findtext('inertial/mass') == '0.02'
    assert rear.findtext('collision/geometry/sphere/radius') == '0.015'
    assert rear.findtext('visual/geometry/sphere/radius') == '0.015'
    assert rear.findtext('collision/surface/friction/ode/mu') == '0.0'
    assert rear.findtext('collision/surface/friction/ode/mu2') == '0.0'

    for joint_name, child_name in [
            ('caster_joint', 'caster_link'),
            ('caster_front_joint', 'caster_front_link')]:
        joint = joints[joint_name]
        assert joint.get('type') == 'fixed'
        assert joint.findtext('parent') == 'base_link'
        assert joint.findtext('child') == child_name


def test_drone_model_plugins():
    root = _parse(os.path.join(MODELS_DIR, 'drone', 'model.sdf'))
    model = root.find('model')
    assert model.get('name') == 'npu_drone'

    motor_plugins = [p for p in model.findall('plugin')
                     if p.get('filename') == 'gz-sim-multicopter-motor-model-system']
    assert len(motor_plugins) == 4
    actuator_numbers = sorted(int(p.findtext('actuator_number'))
                              for p in motor_plugins)
    assert actuator_numbers == [0, 1, 2, 3]
    directions = [p.findtext('turningDirection') for p in motor_plugins]
    assert directions.count('ccw') == 2
    assert directions.count('cw') == 2

    vel = [p for p in model.findall('plugin')
           if p.get('filename') == 'gz-sim-multicopter-control-system']
    assert len(vel) == 1
    vel = vel[0]
    assert vel.findtext('commandSubTopic') == 'gazebo/command/twist'
    rotors = vel.find('rotorConfiguration').findall('rotor')
    assert len(rotors) == 4
    for rotor in rotors:
        assert rotor.findtext('jointName', '').startswith('rotor_')
        assert rotor.findtext('forceConstant') is not None
        assert rotor.findtext('momentConstant') is not None
        assert rotor.findtext('direction') in ('1', '-1')

    odom = [p for p in model.findall('plugin')
            if p.get('filename') == 'gz-sim-odometry-publisher-system']
    assert len(odom) == 1
    assert odom[0].findtext('odom_frame') == 'world'

    camera = None
    base = [l for l in model.findall('link') if l.get('name') == 'base_link'][0]
    for sensor in base.findall('sensor'):
        if sensor.get('name') == 'front_cam':
            camera = sensor
    assert camera is not None
    assert camera.get('type') == 'camera'
    assert camera.findtext('topic') == '/npu/drone/camera/image_raw'
    assert camera.find('pose') is not None


def test_marker_model_and_texture_exist():
    root = _parse(os.path.join(MODELS_DIR, 'marker', 'model.sdf'))
    model = root.find('model')
    mesh = model.find('.//mesh/uri')
    assert mesh is not None
    assert mesh.text.startswith('model://marker/')
    rel = mesh.text.replace('model://marker/', '')
    assert os.path.isfile(os.path.join(MODELS_DIR, 'marker', rel))
    png = os.path.join(MODELS_DIR, 'marker', 'meshes', 'tag36_11_00008.png')
    assert os.path.isfile(png)


def test_course_visual_decorations_are_lightweight_and_outside_arena():
    root = _parse(os.path.join(WORLDS_DIR, 'course_world.sdf'))
    world = root.find('world')
    models = {m.get('name'): m for m in world.findall('model')}
    trees = [m for name, m in models.items() if name.startswith('decor_tree_')]
    benches = [m for name, m in models.items() if name.startswith('decor_bench_')]
    assert len(trees) == 2
    assert len(benches) == 2
    assert len(world.findall('light')) == 1
    gui_pose_text = world.findtext('gui/camera/pose')
    assert gui_pose_text is not None
    gui_pose = [float(value) for value in gui_pose_text.split()]
    assert len(gui_pose) == 6
    assert gui_pose[3] == 0.0, 'default GUI camera must not be rolled upside down'
    assert 'grasspatch' in world.findtext(
        "model[@name='ground_plane']/link/visual[@name='grass_ground']/material/pbr/metal/albedo_map")
    assert world.findtext(
        "model[@name='ground_plane']/link/visual[@name='arena_floor']/pose") == '0 0 0.001 0 0 0'
    for model in trees + benches:
        assert model.findtext('static') == 'true'
        assert not model.findall('.//collision')
        pose = [float(v) for v in model.findtext('pose').split()]
        assert abs(pose[0]) > 6.0 or abs(pose[1]) > 6.0
        for uri in model.findall('.//uri'):
            assert uri.text.startswith('model://npu_visual_assets/')


def test_drone_visual_assets_are_mapped_to_existing_links():
    root = _parse(os.path.join(MODELS_DIR, 'drone', 'model.sdf'))
    model = root.find('model')
    hull = model.find("link[@name='base_link']/visual[@name='hull']/geometry/mesh")
    assert hull.findtext('uri') == 'model://npu_visual_assets/drone/hull.dae'
    assert hull.findtext('scale') == '2.0 1.55 0.7'
    assert model.find("link[@name='base_link']/visual[@name='nose_marker']") is not None
    for index, side in enumerate(('fl', 'rr', 'fr', 'rl')):
        visual = model.find(f"link[@name='rotor_{index}']/visual[@name='propeller_{side}']")
        assert visual is not None
        assert visual.findtext('pose') == '0 0 -0.033507 0 0 0'
        assert visual.findtext('geometry/mesh/scale') == '1.84 1.84 1.84'
        assert visual.findtext('geometry/mesh/uri') == \
            f'model://npu_visual_assets/drone/propeller_{side}.dae'

    display = _parse(os.path.join(MODELS_DIR, 'drone_display', 'model.sdf'))
    assert display.find("model/link/visual[@name='hull']/geometry/mesh/uri").text == \
        'model://npu_visual_assets/drone/hull.dae'
    assert display.find("model/link/visual[@name='hull']/geometry/mesh/scale").text == \
        '2.0 1.55 0.7'
    propellers = [v for v in display.findall('model/link/visual')
                  if v.get('name', '').startswith('propeller_')]
    assert len(propellers) == 4


def test_robot_visual_assets_fit_functional_frames():
    root = _parse(os.path.join(MODELS_DIR, 'robot', 'model.sdf'))
    chassis = root.find("model/link[@name='base_link']/visual[@name='waffle_chassis']/geometry/mesh")
    assert chassis.findtext('uri') == 'model://npu_visual_assets/robot/waffle_base.dae'
    assert chassis.findtext('scale') == '0.000377358 0.000377358 0.000377358'
    for name in ('left_wheel_link', 'right_wheel_link'):
        tire = root.find(f"model/link[@name='{name}']/visual[@name='tire']")
        assert tire.findtext('pose') == '0 0 0 1.5707963 0 0'
        assert tire.findtext('geometry/mesh/scale') == \
            '0.000654345 0.000439207 0.000654345'
    housing = root.find("model/link[@name='lidar_link']/visual[@name='lds_housing']")
    assert housing.findtext('pose') == '0 0 -0.012 0 0 0'
    assert housing.findtext('geometry/mesh/scale') == '0.0009 0.0009 0.0009'


@pytest.mark.parametrize('name', ['ring', 'robot', 'marker', 'drone', 'drone_display'])
def test_model_config_exists(name):
    path = os.path.join(MODELS_DIR, name, 'model.config')
    assert os.path.isfile(path)
    root = _parse(path)
    assert root.find('sdf') is not None
