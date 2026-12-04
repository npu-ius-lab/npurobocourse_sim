import json
import os
import xml.etree.ElementTree as ET


PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_DIR = os.path.join(PKG_DIR, 'models')
ASSETS_DIR = os.path.join(MODELS_DIR, 'npu_visual_assets')


def _parse(path):
    root = ET.parse(path).getroot()
    for element in root.iter():
        if '}' in element.tag:
            element.tag = element.tag.rsplit('}', 1)[-1]
    return root


def _obj(path):
    vertices = []
    faces = []
    comments = []
    with open(path) as f:
        for line in f:
            if line.startswith('#'):
                comments.append(line.strip())
            elif line.startswith('v '):
                vertices.append(tuple(float(v) for v in line.split()[1:4]))
            elif line.startswith('f '):
                faces.append(tuple(int(v) for v in line.split()[1:4]))
    bounds = {
        'min': tuple(min(v[i] for v in vertices) for i in range(3)),
        'max': tuple(max(v[i] for v in vertices) for i in range(3)),
    }
    return vertices, faces, bounds, comments


def _material_effect(root, effect_id):
    return root.find(f"library_effects/effect[@id='{effect_id}']")


def test_torus_geometry_contract():
    path = os.path.join(ASSETS_DIR, 'environment', 'torus.obj')
    vertices, faces, bounds, comments = _obj(path)
    assert len(vertices) == 1105
    assert len(faces) == 2048
    assert bounds['min'] == (-0.56, -0.56, -0.07)
    assert bounds['max'] == (0.56, 0.56, 0.07)
    assert any('major_radius=0.49' in line for line in comments)
    assert any('tube_radius=0.07' in line for line in comments)
    assert any('major_segments=64' in line for line in comments)
    assert any('minor_segments=16' in line for line in comments)


def test_u_skid_geometry_and_shared_visual_contract():
    path = os.path.join(ASSETS_DIR, 'drone', 'u_skid.obj')
    _, faces, bounds, comments = _obj(path)
    assert len(faces) == 1024
    assert bounds['min'][0] >= -0.025000001
    assert bounds['max'][0] <= 0.025000001
    assert bounds['min'][1] >= -0.095000001
    assert bounds['max'][1] <= 0.095000001
    assert bounds['min'][2] >= -0.305000001
    assert bounds['max'][2] <= -0.019
    assert 0.12 + bounds['max'][0] <= 0.145
    assert any('tube_radius=0.005' in line for line in comments)

    template = _parse(os.path.join(MODELS_DIR, 'drone', 'model.sdf.template'))
    display = _parse(os.path.join(MODELS_DIR, 'drone_display', 'model.sdf'))
    expected_uri = 'model://npu_visual_assets/drone/u_skid.stl'
    for name in ('leg_front', 'leg_rear'):
        link = template.find(f"model/link[@name='{name}']")
        visual = link.find("visual[@name='u_skid']")
        assert visual is not None
        assert visual.findtext('geometry/mesh/uri') == expected_uri
        assert visual.find('geometry/box') is None
        link_pose = [float(value) for value in link.findtext('pose').split()]
        visual_pose = [float(value) for value in visual.findtext('pose').split()]
        assert visual_pose == [0.0, 0.0, 0.175, 0.0, 0.0, 0.0]
        attachment_z = link_pose[2] + visual_pose[2] + bounds['max'][2]
        assert abs(attachment_z - (-0.025)) <= 1e-9
        display_visual = display.find(f"model/link/visual[@name='{name}']")
        expected_x = '0.12' if name == 'leg_front' else '-0.12'
        assert display_visual.findtext('pose') == f'{expected_x} 0 0 0 0 0'
        assert display_visual.findtext('geometry/mesh/uri') == expected_uri
        assert display_visual.find('geometry/box') is None


def test_ring_has_single_continuous_visual_and_unchanged_collisions():
    root = _parse(os.path.join(MODELS_DIR, 'ring', 'model.sdf'))
    visuals = root.findall('model/link/visual')
    assert len(visuals) == 1
    visual = visuals[0]
    assert visual.get('name') == 'continuous_torus'
    assert visual.findtext('pose') == '0 0 1.0 1.5707963 0 0'
    assert visual.findtext('geometry/mesh/uri') == \
        'model://npu_visual_assets/environment/torus.stl'
    assert not root.findall("model/link/visual[@name='segment_0']")

    with open(os.path.join(PKG_DIR, 'test', 'data', 'ring_collisions.json')) as f:
        baseline = json.load(f)['collisions']
    current = [ET.tostring(item, encoding='unicode') for item in root.findall('model/link/collision')]
    assert current == baseline
    assert len(current) == 8


def test_robot_material_colors_are_bound_correctly():
    waffle = _parse(os.path.join(ASSETS_DIR, 'robot', 'waffle_base.dae'))
    effect = _material_effect(waffle, 'Material-effect')
    assert effect.findtext('profile_COMMON/technique/lambert/diffuse/color') == \
        '0.16 0.24 0.30 1'
    assert waffle.find("library_geometries/geometry[@id='Cube_002-mesh']/mesh/triangles").get(
        'material') == 'Material-material'
    instance = waffle.find("library_visual_scenes/visual_scene/node[@id='Cube_001']/instance_geometry")
    assert instance.find('bind_material/technique_common/instance_material').get(
        'target') == '#Material-material'

    lds = _parse(os.path.join(ASSETS_DIR, 'robot', 'lds.dae'))
    effect = _material_effect(lds, 'RefinementBlack-effect')
    assert effect.findtext('profile_COMMON/technique/lambert/diffuse/color') == \
        '0.03 0.035 0.04 1'
    for triangles in lds.findall('library_geometries/geometry/mesh/triangles'):
        assert triangles.get('material') == 'RefinementBlack-material'
    for instance in lds.findall('library_visual_scenes/visual_scene/node/instance_geometry'):
        assert instance.find('bind_material/technique_common/instance_material').get(
            'target') == '#RefinementBlack-material'

    tire = _parse(os.path.join(ASSETS_DIR, 'robot', 'tire.dae'))
    effect = _material_effect(tire, 'RefinementTire-effect')
    assert effect.findtext('profile_COMMON/technique/lambert/diffuse/color') == \
        '0.04 0.045 0.05 1'
    triangles = tire.find('library_geometries/geometry/mesh/triangles')
    assert triangles.get('material') == 'RefinementTire-material'
    instance = tire.find('library_visual_scenes/visual_scene/node/instance_geometry')
    assert instance.find('bind_material/technique_common/instance_material').get(
        'target') == '#RefinementTire-material'


def test_runtime_stl_assets_exist():
    with open(os.path.join(ASSETS_DIR, 'environment', 'torus.stl')) as f:
        torus = f.read()
    assert torus.startswith('solid torus')
    assert torus.count('facet normal') == 2048
    assert torus.rstrip().endswith('endsolid torus')
    with open(os.path.join(ASSETS_DIR, 'drone', 'u_skid.stl')) as f:
        skid = f.read()
    assert skid.startswith('solid u_skid')
    assert skid.count('facet normal') == 1024
    assert skid.rstrip().endswith('endsolid u_skid')

    for relative in ('drone/u_skid_dark.png', 'environment/torus_orange.png'):
        with open(os.path.join(ASSETS_DIR, relative), 'rb') as f:
            texture = f.read()
        assert texture.startswith(b'\x89PNG\r\n\x1a\n')
        assert int.from_bytes(texture[16:20], 'big') == 1
        assert int.from_bytes(texture[20:24], 'big') == 1

    for relative in (
            'drone/model.sdf', 'drone/model.sdf.template',
            'drone_display/model.sdf', 'ring/model.sdf'):
        root = _parse(os.path.join(MODELS_DIR, relative))
        for element in root.iter():
            uri = (element.text or '').strip()
            if uri.startswith('model://npu_visual_assets/'):
                asset = uri.removeprefix('model://npu_visual_assets/')
                assert os.path.isfile(os.path.join(ASSETS_DIR, asset)), (relative, uri)


def test_generated_resources_manifest_and_budget():
    with open(os.path.join(ASSETS_DIR, 'assets.json')) as f:
        manifest = json.load(f)
    entries = {asset['id']: asset for asset in manifest['assets']}
    for identifier, relative in (
            ('npu_torus_obj_v1', 'environment/torus.stl'),
            ('npu_u_skid_obj_v1', 'drone/u_skid.stl')):
        asset = entries[identifier]
        assert asset['source_type'] == 'generated'
        assert asset['license'] == 'CC0-1.0'
        assert asset['version'] == '1'
        assert relative in asset['files']
        assert os.path.isfile(os.path.join(ASSETS_DIR, relative))
    skid_asset = entries['npu_u_skid_obj_v1']
    assert 'drone/u_skid_dark.png' in skid_asset['files']
    assert os.path.isfile(os.path.join(ASSETS_DIR, 'drone', 'u_skid_dark.png'))
    torus_asset = entries['npu_torus_obj_v1']
    assert 'environment/torus_orange.png' in torus_asset['files']
    assert os.path.isfile(os.path.join(ASSETS_DIR, 'environment', 'torus_orange.png'))
    obj_bytes = sum(os.path.getsize(os.path.join(ASSETS_DIR, relative))
                    for relative in ('environment/torus.obj', 'drone/u_skid.obj'))
    assert obj_bytes <= 256 * 1024
    assert manifest['total_payload_bytes'] <= 50 * 1024 * 1024
