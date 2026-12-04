#!/usr/bin/env python3
"""Deterministically generate the refinement torus and U-skid OBJ assets."""

import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

GENERATOR_VERSION = '1'
R = 0.49
TUBE = 0.07
MAJOR = 64
MINOR = 16
REPO = Path(__file__).resolve().parents[3]
ASSETS = REPO / 'src' / 'npu_sim_description' / 'models' / 'npu_visual_assets'
TORUS_PATH = ASSETS / 'environment' / 'torus.obj'
SKID_PATH = ASSETS / 'drone' / 'u_skid.obj'
MANIFEST_PATH = ASSETS / 'assets.json'
README_PATH = ASSETS / 'README.md'
CC0 = 'licenses/CC0-1.0.txt'
PROJECT_URL = 'https://github.com/npu-ius-lab/npurobocourse_sim_ros2'


def fmt(value):
    if abs(value) < 0.0000000005:
        value = 0.0
    return f'{value:.9f}'


def write_png(path, rgba):
    """Write a 1x1 RGBA PNG using only the standard library."""
    def chunk(kind, payload):
        return (struct.pack('>I', len(payload)) + kind + payload
                + struct.pack('>I', zlib.crc32(kind + payload) & 0xffffffff))
    header = struct.pack('>IIBBBBB', 1, 1, 8, 6, 0, 0, 0)
    data = b'\x89PNG\r\n\x1a\n'
    data += chunk(b'IHDR', header)
    data += chunk(b'IDAT', zlib.compress(b'\x00' + bytes(rgba)))
    data += chunk(b'IEND', b'')
    path.write_bytes(data)


def write_obj(path, vertices, faces, parameters, material):
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        '# Deterministic procedural mesh; generator version ' + GENERATOR_VERSION,
        '# ' + parameters,
        f'# vertices={len(vertices)} triangles={len(faces)}',
    ]
    if material is not None:
        mtl_name, ka, kd, ks = material
        path.with_suffix('.mtl').write_text(
            f'newmtl {mtl_name}\n'
            f'Ka {ka}\nKd {kd}\nKs {ks}\nNs 50\nNi 1.45\nd 1.0\nillum 2\n')
        lines += [f'mtllib {path.with_suffix(".mtl").name}', f'usemtl {mtl_name}']
    lines += [f'v {fmt(x)} {fmt(y)} {fmt(z)}' for x, y, z in vertices]
    lines += [f'f {a} {b} {c}' for a, b, c in faces]
    path.write_text('\n'.join(lines) + '\n')


def torus():
    vertices = []
    faces = []
    for i in range(MAJOR + 1):
        u = 2.0 * math.pi * i / MAJOR
        for j in range(MINOR + 1):
            v = 2.0 * math.pi * j / MINOR
            vertices.append((
                (R + TUBE * math.cos(v)) * math.cos(u),
                (R + TUBE * math.cos(v)) * math.sin(u),
                TUBE * math.sin(v),
            ))
    stride = MINOR + 1
    for i in range(MAJOR):
        for j in range(MINOR):
            a = i * stride + j + 1
            b = (i + 1) * stride + j + 1
            c = (i + 1) * stride + j + 2
            d = i * stride + j + 2
            faces.append((a, b, d))
            faces.append((b, c, d))
    params = (
        f'torus major_radius={R} tube_radius={TUBE} '
        f'major_segments={MAJOR} minor_segments={MINOR} plane=XY axis=Z')
    write_obj(TORUS_PATH, vertices, faces, params, None)
    return len(vertices), len(faces)


def tube_mesh(points, sides=16, radius=0.005):
    """Create a tube around one polyline, including end caps."""
    vertices = []
    faces = []
    for index, point in enumerate(points):
        if index == 0:
            tangent = tuple(points[1][k] - point[k] for k in range(3))
        elif index == len(points) - 1:
            tangent = tuple(point[k] - points[index - 1][k] for k in range(3))
        else:
            tangent = tuple(points[index + 1][k] - points[index - 1][k] for k in range(3))
        length = math.sqrt(sum(value * value for value in tangent))
        tangent = tuple(value / length for value in tangent)
        reference = (0.0, 1.0, 0.0)
        if abs(sum(tangent[k] * reference[k] for k in range(3))) > 0.95:
            reference = (1.0, 0.0, 0.0)
        cross = (
            tangent[1] * reference[2] - tangent[2] * reference[1],
            tangent[2] * reference[0] - tangent[0] * reference[2],
            tangent[0] * reference[1] - tangent[1] * reference[0],
        )
        cross_length = math.sqrt(sum(value * value for value in cross))
        normal = tuple(value / cross_length for value in cross)
        for side in range(sides):
            angle = 2.0 * math.pi * side / sides
            vertices.append(tuple(
                point[k] + radius * (math.cos(angle) * reference[k]
                                     + math.sin(angle) * normal[k])
                for k in range(3)))
    for ring in range(len(points) - 1):
        for side in range(sides):
            a = ring * sides + side + 1
            b = ring * sides + (side + 1) % sides + 1
            c = (ring + 1) * sides + (side + 1) % sides + 1
            d = (ring + 1) * sides + side + 1
            faces.append((a, b, d))
            faces.append((b, c, d))
    start_center = len(vertices) + 1
    vertices.append(points[0])
    end_center = len(vertices) + 1
    vertices.append(points[-1])
    for side in range(sides):
        next_side = (side + 1) % sides
        faces.append((start_center, next_side + 1, side + 1))
        a = (len(points) - 1) * sides + side + 1
        b = (len(points) - 1) * sides + next_side + 1
        faces.append((end_center, a, b))
    return vertices, faces


def u_skid():
    vertices = []
    faces = []
    for y in (-0.09, 0.09):
        path = [(-0.02, y, -0.025), (-0.02, y, -0.28)]
        for step in range(1, 13):
            angle = math.pi + math.pi * step / 12
            path.append((0.02 * math.cos(angle), y, -0.28 + 0.02 * math.sin(angle)))
        path.append((0.02, y, -0.025))
        new_vertices, new_faces = tube_mesh(path)
        offset = len(vertices)
        vertices.extend(new_vertices)
        faces.extend(tuple(index + offset for index in face) for face in new_faces)
    cross_vertices, cross_faces = tube_mesh([
        (0.0, -0.09, -0.30),
        (0.0, 0.09, -0.30),
    ])
    offset = len(vertices)
    vertices.extend(cross_vertices)
    faces.extend(tuple(index + offset for index in face) for face in cross_faces)
    params = (
        'u_skid half_width=0.02 tube_radius=0.005 top_z=-0.025 '
        'bottom_z=-0.30 rail_y=+-0.09 arc_segments=12 tube_segments=16')
    write_obj(SKID_PATH, vertices, faces, params, None)
    return len(vertices), len(faces)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def torus_normals(vertices):
    normals = []
    for x, y, z in vertices:
        radius = math.hypot(x, y)
        if radius == 0:
            normals.append((0.0, 0.0, 1.0))
            continue
        centerline = (R * x / radius, R * y / radius, 0.0)
        normal = (x - centerline[0], y - centerline[1], z)
        length = math.sqrt(sum(value * value for value in normal))
        normals.append(tuple(value / length for value in normal))
    return normals


def face_normals(vertices, faces):
    normals = {}
    for a, b, c in faces:
        p0 = vertices[a - 1]
        p1 = vertices[b - 1]
        p2 = vertices[c - 1]
        u = tuple(p1[i] - p0[i] for i in range(3))
        v = tuple(p2[i] - p0[i] for i in range(3))
        normal = (
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        )
        length = math.sqrt(sum(value * value for value in normal))
        if length == 0:
            normal = (0.0, 0.0, 1.0)
        else:
            normal = tuple(value / length for value in normal)
        for index in (a, b, c):
            normals[index] = normal
    return [normals.get(index, (0.0, 0.0, 1.0)) for index in range(1, len(vertices) + 1)]


def write_dae(path, vertices, faces, material_name, diffuse, normals=None):
    root = ET.Element('COLLADA', {
        'xmlns': 'http://www.collada.org/2005/11/COLLADASchema',
        'version': '1.4.1',
    })
    ET.SubElement(root, 'asset')
    effects = ET.SubElement(root, 'library_effects')
    effect = ET.SubElement(effects, 'effect', {'id': material_name + '-effect'})
    profile = ET.SubElement(effect, 'profile_COMMON')
    technique = ET.SubElement(profile, 'technique', {'sid': 'common'})
    lambert = ET.SubElement(technique, 'phong')
    emission = ET.SubElement(lambert, 'emission')
    ET.SubElement(emission, 'color', {'sid': 'emission'}).text = '0 0 0 1'
    diffuse_element = ET.SubElement(lambert, 'diffuse')
    ET.SubElement(diffuse_element, 'color', {'sid': 'diffuse'}).text = diffuse
    ambient_element = ET.SubElement(lambert, 'ambient')
    ET.SubElement(ambient_element, 'color', {'sid': 'ambient'}).text = diffuse
    specular_element = ET.SubElement(lambert, 'specular')
    ET.SubElement(specular_element, 'color', {'sid': 'specular'}).text = '0 0 0 1'
    materials = ET.SubElement(root, 'library_materials')
    material = ET.SubElement(materials, 'material', {
        'id': material_name + '-material', 'name': material_name})
    ET.SubElement(material, 'instance_effect', {'url': '#' + material_name + '-effect'})
    geometries = ET.SubElement(root, 'library_geometries')
    geometry = ET.SubElement(geometries, 'geometry', {'id': 'RefinementMesh', 'name': 'RefinementMesh'})
    mesh = ET.SubElement(geometry, 'mesh')
    source = ET.SubElement(mesh, 'source', {'id': 'RefinementPositions'})
    array = ET.SubElement(source, 'float_array', {
        'id': 'RefinementPositions-array', 'count': str(len(vertices) * 3)})
    array.text = ' '.join(fmt(value) for vertex in vertices for value in vertex)
    common = ET.SubElement(source, 'technique_common')
    accessor = ET.SubElement(common, 'accessor', {
        'source': '#RefinementPositions-array',
        'count': str(len(vertices)), 'stride': '3'})
    for name in ('X', 'Y', 'Z'):
        ET.SubElement(accessor, 'param', {'name': name, 'type': 'float'})
    vertices_element = ET.SubElement(mesh, 'vertices', {'id': 'RefinementVertices'})
    ET.SubElement(vertices_element, 'input', {
        'semantic': 'POSITION', 'source': '#RefinementPositions'})
    if normals is not None:
        normal_source = ET.SubElement(mesh, 'source', {'id': 'RefinementNormals'})
        normal_array = ET.SubElement(normal_source, 'float_array', {
            'id': 'RefinementNormals-array', 'count': str(len(normals) * 3)})
        normal_array.text = ' '.join(fmt(value) for normal in normals for value in normal)
        normal_common = ET.SubElement(normal_source, 'technique_common')
        normal_accessor = ET.SubElement(normal_common, 'accessor', {
            'source': '#RefinementNormals-array',
            'count': str(len(normals)), 'stride': '3'})
        for name in ('X', 'Y', 'Z'):
            ET.SubElement(normal_accessor, 'param', {'name': name, 'type': 'float'})
        ET.SubElement(vertices_element, 'input', {
            'semantic': 'NORMAL', 'source': '#RefinementNormals'})
    uv_source = ET.SubElement(mesh, 'source', {'id': 'RefinementUV'})
    uv_array = ET.SubElement(uv_source, 'float_array', {
        'id': 'RefinementUV-array', 'count': str(len(vertices) * 2)})
    uv_values = []
    for index in range(len(vertices)):
        uv_values.extend(((index % 64) / 64.0, (index // 64 % 64) / 64.0))
    uv_array.text = ' '.join(fmt(value) for value in uv_values)
    uv_common = ET.SubElement(uv_source, 'technique_common')
    uv_accessor = ET.SubElement(uv_common, 'accessor', {
        'source': '#RefinementUV-array', 'count': str(len(vertices)), 'stride': '2'})
    for name in ('S', 'T'):
        ET.SubElement(uv_accessor, 'param', {'name': name, 'type': 'float'})
    triangles = ET.SubElement(mesh, 'triangles', {
        'count': str(len(faces)), 'material': material_name + '-material'})
    ET.SubElement(triangles, 'input', {
        'semantic': 'VERTEX', 'source': '#RefinementVertices', 'offset': '0'})
    if normals is not None:
        ET.SubElement(triangles, 'input', {
            'semantic': 'NORMAL', 'source': '#RefinementNormals', 'offset': '0'})
    ET.SubElement(triangles, 'input', {
        'semantic': 'TEXCOORD', 'source': '#RefinementUV', 'offset': '2', 'set': '0'})
    ET.SubElement(triangles, 'p').text = ' '.join(
        str(index) for face in faces for index in face)
    scenes = ET.SubElement(root, 'library_visual_scenes')
    scene = ET.SubElement(scenes, 'visual_scene', {'id': 'Scene', 'name': 'Scene'})
    node = ET.SubElement(scene, 'node', {'id': 'RefinementNode', 'name': 'RefinementNode', 'type': 'NODE'})
    geometry_instance = ET.SubElement(node, 'instance_geometry', {'url': '#RefinementMesh'})
    binding = ET.SubElement(geometry_instance, 'bind_material')
    common_binding = ET.SubElement(binding, 'technique_common')
    ET.SubElement(common_binding, 'instance_material', {
        'symbol': material_name + '-material',
        'target': '#' + material_name + '-material',
    })
    ET.SubElement(common_binding, 'bind_vertex_input', {
        'semantic': 'UVMap', 'input_semantic': 'TEXCOORD', 'input_set': '0'})
    scene_instance = ET.SubElement(root, 'scene')
    ET.SubElement(scene_instance, 'instance_visual_scene', {'url': '#Scene'})
    tree = ET.ElementTree(root)
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


def write_stl(path, vertices, faces, solid_name):
    lines = [f'solid {solid_name}']
    for a, b, c in faces:
        p0 = vertices[a - 1]
        p1 = vertices[b - 1]
        p2 = vertices[c - 1]
        u = tuple(p1[i] - p0[i] for i in range(3))
        v = tuple(p2[i] - p0[i] for i in range(3))
        normal = (
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        )
        length = math.sqrt(sum(value * value for value in normal))
        if length == 0:
            normal = (0.0, 0.0, 1.0)
        else:
            normal = tuple(value / length for value in normal)
        lines.append(f'  facet normal {fmt(normal[0])} {fmt(normal[1])} {fmt(normal[2])}')
        lines.append('    outer loop')
        for point in (p0, p1, p2):
            lines.append(f'      vertex {fmt(point[0])} {fmt(point[1])} {fmt(point[2])}')
        lines.append('    endloop')
        lines.append('  endfacet')
    lines.append(f'endsolid {solid_name}')
    path.write_text('\n'.join(lines) + '\n')


def read_obj(path):
    vertices = []
    faces = []
    for line in path.read_text().splitlines():
        if line.startswith('v '):
            vertices.append(tuple(float(value) for value in line.split()[1:4]))
        elif line.startswith('f '):
            faces.append(tuple(int(value) for value in line.split()[1:4]))
    return vertices, faces


def generated_entry(identifier, purpose, path, relative, modifications, stl_relative,
                    extra_files=()):
    files = [relative, stl_relative, *extra_files, CC0]
    sha = {name: sha256(ASSETS / name) for name in files}
    return {
        'id': identifier,
        'purpose': purpose,
        'source_type': 'generated',
        'source_url': PROJECT_URL,
        'owner': 'NPU IUS Lab',
        'model_or_package': 'procedural OBJ',
        'version': GENERATOR_VERSION,
        'license': 'CC0-1.0',
        'license_file': CC0,
        'files': files,
        'modifications': modifications,
        'sha256': sha,
    }


def update_manifest():
    manifest = json.loads(MANIFEST_PATH.read_text())
    generated = [
        generated_entry(
            'npu_torus_obj_v1', 'environment', TORUS_PATH,
            'environment/torus.obj',
            [f'程序生成 64×16 torus 及 1×1 橙色纹理，主半径 {R} m、管径半径 {TUBE} m，生成器版本 {GENERATOR_VERSION}。'],
            'environment/torus.stl', extra_files=('environment/torus_orange.png',)),
        generated_entry(
            'npu_u_skid_obj_v1', 'drone', SKID_PATH, 'drone/u_skid.obj',
            [f'程序生成前后共用 U 形细管滑橇及 1×1 深灰纹理，管半径 0.005 m，生成器版本 {GENERATOR_VERSION}。'],
            'drone/u_skid.stl', extra_files=('drone/u_skid_dark.png',)),
    ]
    for entry in generated:
        manifest['assets'] = [asset for asset in manifest['assets'] if asset['id'] != entry['id']]
        manifest['assets'].append(entry)
    for asset in manifest['assets']:
        if asset['id'] == 'nav2_minimal_tb3_sim_1_0_1':
            asset['modifications'] = [
                '底盘 DAE 移除相机、灯光和辅助 Cube 节点，补齐材质绑定并改为蓝灰 0.16 0.24 0.30。',
                'LDS 和轮胎 DAE 补齐材质绑定，分别改为近黑 0.03 0.035 0.04 和深灰 0.04 0.045 0.05。',
                '未导入 donor SDF、URDF、传感器或插件；未改变顶点、索引、节点矩阵或视觉缩放。',
            ]
        for relative in asset['files']:
            asset['sha256'][relative] = sha256(ASSETS / relative)
    unique_files = sorted({name for asset in manifest['assets'] for name in asset['files']})
    manifest['total_payload_bytes'] = sum((ASSETS / name).stat().st_size for name in unique_files)
    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    return manifest


def update_readme(manifest):
    rows = []
    for asset in manifest['assets']:
        rows.append(
            f'| {asset["purpose"]} | {asset["model_or_package"]} | '
            f'{asset["version"]} | {asset["license"]} | {asset["source_url"]} |')
    content = f'''# NPU Gazebo 视觉资源

本目录保存课程仿真使用的精选第三方网格、材质、纹理、许可证，以及项目内确定性生成的轻量 OBJ。正常构建与 launch 仅使用本地 `model://npu_visual_assets/...` 资源，不访问 Gazebo Fuel。

## 资源清单

| 用途 | 模型或包 | 固定版本 | 许可证 | 来源 |
|---|---|---:|---|---|
{chr(10).join(rows)}

机器可读来源、文件清单、SHA-256 和修改说明见 `assets.json`。许可证位于 `licenses/`。

## 程序生成资源

- `environment/torus.obj`：64×16 分段，主半径 0.49 m、管径半径 0.07 m、2048 个三角形。
- `environment/torus_orange.png`：生成器写出的 1×1 橙色 RGBA 纹理。
- `drone/u_skid.obj`：前后共用的 U 形细管滑橇，管半径 0.005 m。
- `drone/u_skid_dark.png`：生成器写出的 1×1 深灰 RGBA 纹理，供动态和显示无人机滑橇共用。
- Gazebo 运行时使用与 OBJ 几何一致的 ASCII STL；OBJ 保留为确定性源文件。
- 生成器：`src/npu_sim_description/tools/generate_refinement_meshes.py`，版本 1，仅使用 Python 标准库。
- 生成器属于开发工具，不在正常构建或 launch 时执行。

## 资源预算

- 清单内文件总大小：**{manifest['total_payload_bytes']} bytes**（{manifest['total_payload_bytes'] / 1024 / 1024:.3f} MiB）。
- 预算上限：50 MiB。
- 同一 CC0 许可证由多个资源共享，预算仅计算一次。

## 导入边界

- 不导入 donor 的 Gazebo 插件、ROS 节点、控制配置、惯性或传感器。
- 不导入 bench 碰撞网格、未引用的 Metal/Rough 纹理或任何缩略图。
- 不保留对 Fuel、`package://`、用户缓存或绝对路径的运行时依赖。
- 后续模型改造只能在现有功能 SDF 的 `<visual>` 中引用这些资源，并需保持 `assets.json` 哈希同步。
'''
    README_PATH.write_text(content)


def main():
    torus_vertices, torus_faces = torus()
    skid_vertices, skid_faces = u_skid()
    if torus_faces != 2048:
        raise RuntimeError(f'unexpected torus triangle count: {torus_faces}')
    if torus_faces + skid_faces > 8192:
        raise RuntimeError('triangle budget exceeded')
    obj_bytes = TORUS_PATH.stat().st_size + SKID_PATH.stat().st_size
    if obj_bytes > 256 * 1024:
        raise RuntimeError(f'OBJ size budget exceeded: {obj_bytes}')
    torus_vertices_data, torus_faces_data = read_obj(TORUS_PATH)
    write_stl(ASSETS / 'environment' / 'torus.stl', torus_vertices_data, torus_faces_data, 'torus')
    skid_vertices_data, skid_faces_data = read_obj(SKID_PATH)
    write_stl(ASSETS / 'drone' / 'u_skid.stl', skid_vertices_data, skid_faces_data, 'u_skid')
    write_png(ASSETS / 'drone' / 'u_skid_dark.png', (40, 45, 50, 255))
    write_png(ASSETS / 'environment' / 'torus_orange.png', (219, 122, 36, 255))
    manifest = update_manifest()
    update_readme(manifest)
    result = {
        'torus_vertices': torus_vertices,
        'torus_triangles': torus_faces,
        'u_skid_vertices': skid_vertices,
        'u_skid_triangles': skid_faces,
        'total_triangles': torus_faces + skid_faces,
        'obj_bytes': obj_bytes,
        'total_payload_bytes': manifest['total_payload_bytes'],
    }
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
