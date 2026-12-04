import ast
import copy
import hashlib
import json
import os
import xml.etree.ElementTree as ET

import yaml


PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIR = os.path.dirname(PKG_DIR)
MODELS_DIR = os.path.join(PKG_DIR, 'models')
WORLD_PATH = os.path.join(PKG_DIR, 'worlds', 'course_world.sdf')
BASELINE_PATH = os.path.join(PKG_DIR, 'test', 'data', 'functional_baseline.json')

with open(BASELINE_PATH) as f:
    BASELINE = json.load(f)


def _render_drone():
    preset_path = os.path.join(PKG_DIR, 'config', 'camera_presets', 'forward.yaml')
    with open(preset_path) as f:
        preset = yaml.safe_load(f)
    template_path = os.path.join(MODELS_DIR, 'drone', 'model.sdf.template')
    with open(template_path) as f:
        text = f.read()
    xyz = ' '.join(f'{v:.10g}' for v in preset['translation'])
    rpy = ' '.join(f'{v:.10g}' for v in preset['rpy'])
    rendered = text.replace('{{ camera_xyz }}', xyz).replace('{{ camera_rpy }}', rpy)
    assert '{{' not in rendered
    return rendered


def _normalized(element, strip_visual=False):
    root = copy.deepcopy(element)
    if strip_visual:
        for parent in root.iter():
            for child in list(parent):
                if child.tag == 'visual':
                    parent.remove(child)
    for item in root.iter():
        if item.text is not None:
            item.text = item.text.strip()
        item.tail = None
    return ET.canonicalize(ET.tostring(root, encoding='unicode'))


def _digest(element, strip_visual=False):
    return hashlib.sha256(_normalized(element, strip_visual).encode()).hexdigest()


def _file_digest(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def _parse(path):
    return ET.parse(path).getroot()


def _world_protected_nodes():
    world = _parse(WORLD_PATH).find('world')
    protected = {
        'gravity': _digest(world.find('gravity')),
        'magnetic_field': _digest(world.find('magnetic_field')),
        'atmosphere': _digest(world.find('atmosphere')),
        'physics': _digest(world.find('physics')),
    }
    for plugin in world.findall('plugin'):
        protected[f'plugin:{plugin.get("filename")}'] = _digest(plugin)
    for model in world.findall('model'):
        if model.get('name') in (
                'ground_plane', 'arena', 'obstacle_1', 'obstacle_2', 'obstacle_3'):
            protected[f'model:{model.get("name")}'] = _digest(model, strip_visual=True)
    for include in world.findall('include'):
        if include.findtext('name') == 'ring':
            protected['include:ring'] = _digest(include)
    return protected


def _launch_constant(path, name):
    with open(path) as f:
        tree = ast.parse(f.read(), filename=path)
    for statement in tree.body:
        if isinstance(statement, ast.Assign):
            for target in statement.targets:
                if isinstance(target, ast.Name) and target.id == name:
                    return ast.literal_eval(statement.value)
    raise AssertionError(f'{name} not found in {path}')


def test_baseline_is_pinned_to_unmodified_source():
    assert BASELINE['source_commit'] == '4df299f'


def test_drone_nonvisual_contract():
    root = ET.fromstring(_render_drone())
    assert _digest(root, strip_visual=True) == BASELINE['drone_nonvisual_sha256']


def test_robot_nonvisual_contract():
    root = _parse(os.path.join(MODELS_DIR, 'robot', 'model.sdf'))
    assert _digest(root, strip_visual=True) == BASELINE['robot_nonvisual_sha256']


def test_drone_display_nonvisual_contract():
    root = _parse(os.path.join(MODELS_DIR, 'drone_display', 'model.sdf'))
    assert _digest(root, strip_visual=True) == BASELINE['drone_display_nonvisual_sha256']
    model = root.find('model')
    assert model.findtext('static') == 'true'
    assert not model.findall('.//sensor')
    assert not model.findall('.//plugin')
    assert not model.findall('.//collision')


def test_world_protected_nodes():
    assert _world_protected_nodes() == BASELINE['world_protected_nodes']


def test_marker_files_unchanged():
    for relative, expected in BASELINE['marker_files_sha256'].items():
        assert _file_digest(os.path.join(MODELS_DIR, 'marker', relative)) == expected


def test_camera_contract():
    expected = BASELINE['key_contracts']['camera']
    root = ET.fromstring(_render_drone())
    camera = root.find("model/link[@name='base_link']/sensor[@name='front_cam']")
    assert camera is not None
    actual = {
        'topic': camera.findtext('topic'),
        'frame_id': camera.findtext('gz_frame_id'),
        'update_rate': camera.findtext('update_rate'),
        'horizontal_fov': camera.findtext('camera/horizontal_fov'),
        'width': camera.findtext('camera/image/width'),
        'height': camera.findtext('camera/image/height'),
        'format': camera.findtext('camera/image/format'),
        'near': camera.findtext('camera/clip/near'),
        'far': camera.findtext('camera/clip/far'),
    }
    for key, value in actual.items():
        assert value == expected[key]
    for name in ('forward', 'down'):
        path = os.path.join(PKG_DIR, 'config', 'camera_presets', name + '.yaml')
        with open(path) as f:
            assert yaml.safe_load(f) == expected['presets'][name]


def test_lidar_and_diff_drive_contract():
    root = _parse(os.path.join(MODELS_DIR, 'robot', 'model.sdf'))
    lidar = root.find("model/link[@name='lidar_link']/sensor[@name='lidar']")
    expected_lidar = BASELINE['key_contracts']['lidar']
    actual_lidar = {
        'topic': lidar.findtext('topic'),
        'frame_id': lidar.findtext('gz_frame_id'),
        'update_rate': lidar.findtext('update_rate'),
        'samples': lidar.findtext('lidar/scan/horizontal/samples'),
        'min_angle': lidar.findtext('lidar/scan/horizontal/min_angle'),
        'max_angle': lidar.findtext('lidar/scan/horizontal/max_angle'),
        'min_range': lidar.findtext('lidar/range/min'),
        'max_range': lidar.findtext('lidar/range/max'),
    }
    assert actual_lidar == expected_lidar

    drive = root.find("model/plugin[@filename='gz-sim-diff-drive-system']")
    expected_drive = BASELINE['key_contracts']['robot_drive']
    actual_drive = {key: drive.findtext(key) for key in expected_drive}
    assert actual_drive == expected_drive


def test_spawn_and_ring_contract():
    bringup_launch = os.path.join(SRC_DIR, 'npu_sim_bringup', 'launch')
    sim_launch = os.path.join(bringup_launch, 'sim.launch.py')
    display_launch = os.path.join(bringup_launch, 'sim_real.launch.py')
    expected = BASELINE['key_contracts']['spawn']
    assert _launch_constant(sim_launch, 'DRONE_SPAWN') == expected['drone']
    assert _launch_constant(sim_launch, 'ROBOT_SPAWN') == expected['robot']
    assert _launch_constant(display_launch, 'DISPLAY_SPAWN') == expected['display']
    assert _launch_constant(sim_launch, 'WORLD_NAME') == BASELINE['key_contracts']['world_name']
    assert _launch_constant(display_launch, 'WORLD_NAME') == BASELINE['key_contracts']['world_name']

    world = _parse(WORLD_PATH).find('world')
    assert world.get('name') == BASELINE['key_contracts']['world_name']
    rings = [include for include in world.findall('include')
             if include.findtext('name') == 'ring']
    assert len(rings) == 1
    expected_ring = BASELINE['key_contracts']['ring']
    assert rings[0].findtext('uri') == expected_ring['uri']
    assert rings[0].findtext('name') == expected_ring['name']
    assert rings[0].findtext('pose') == expected_ring['pose']
