#!/usr/bin/env python3

# Software License Agreement (BSD)
#
# @author    Ahmed Hamouda <ahmed.hamouda@rockwellautomation.com>
# @copyright (c) 2026, Rockwell Automation Technologies, Inc., All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of Rockwell Automation Technologies nor the names of its contributors
#   may be used to endorse or promote products derived from this software
#   without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""URDF -> MJCF pipeline driven by ``<mujoco ...>`` blocks in the URDF."""

import argparse
from copy import deepcopy
from dataclasses import dataclass
import hashlib
import json
import logging
import os
from pathlib import Path
from typing import TYPE_CHECKING
from xml.etree import ElementTree
from xml.etree.ElementTree import Element

from mjcf_utils import (
    find_element,
    get_or_create_child,
    merge_element,
    merge_model_sections,
    parse_xml,
    resolve_asset_paths,
    serialize_mjcf,
    strip_plugin,
)

if TYPE_CHECKING:
    import trimesh

LOGGER = logging.getLogger(Path(__file__).stem)

MUJOCO_TAG = 'mujoco'
REFERENCE = 'reference'
GPU_LIDAR = 'gpu_lidar'
IMU = 'imu'
# Relative, so it resolves under the namespace of the node that reads it.
DEFAULT_TOPIC = 'robot_description'
TOPIC_TIMEOUT_S = 30.0
MUJOCO_MESH_FORMATS = frozenset({'.stl', '.obj', '.msh'})
# Converted meshes go in this folder next to the generated MJCF.
MESH_DIR_NAME = 'meshes'


@dataclass(frozen=True)
class MeshPart:
    """One single-colour OBJ cut from a mesh MuJoCo cannot load, with its URDF ``rgba`` colour."""

    path: Path
    rgba: str


def convert_urdf_to_mjcf(
    *,
    urdf_path: Path | None = None,
    topic: str | None = None,
    timeout_s: float = TOPIC_TIMEOUT_S,
    output_path: Path | None = None,
    no_ros2_control: bool = False,
    node=None,
) -> str:
    """
    Return MJCF text converted from a URDF source: a file/xacro or a topic.

    Meshes MuJoCo cannot load are converted into a ``meshes`` folder next to ``output_path``.
    """
    # urdf_path wins over topic; file has a base dir to resolve relative paths, topic has none
    if urdf_path is not None:
        LOGGER.info(f"generating MJCF from '{urdf_path}'")
        urdf_text = read_urdf_from_file(urdf_path)
        base_dir = urdf_path.parent
    elif topic is not None:
        LOGGER.info(f"generating MJCF from topic '{topic}'")
        urdf_text = read_urdf_from_topic(topic, timeout_s, node=node)
        base_dir = None
    else:
        raise ValueError('no URDF source given: set urdf_path or topic')
    mesh_dir = output_path.parent / MESH_DIR_NAME if output_path is not None else None
    mjcf_text = urdf_text_to_mjcf(
        urdf_text, no_ros2_control=no_ros2_control, base_dir=base_dir, mesh_dir=mesh_dir
    )
    if output_path is not None:
        write_mjcf(mjcf_text, output_path)
    return mjcf_text


def read_urdf_from_file(path: Path) -> str:
    """Return URDF text from a file, expanding xacro when the name ends in ``.xacro``."""
    if not path.is_file():
        raise FileNotFoundError(f'robot description file not found: {path}')
    if path.name.endswith('.xacro'):
        import xacro

        try:
            text = xacro.process_file(str(path)).toprettyxml(indent='  ')
        except Exception as error:
            raise RuntimeError(f"xacro failed to process '{path}': {error}") from error
    else:
        text = path.read_text()
    if not text.strip():
        raise ValueError(f'robot description file is empty: {path}')
    return text


def read_urdf_from_topic(
    topic: str = DEFAULT_TOPIC, timeout_s: float = TOPIC_TIMEOUT_S, node=None
) -> str:
    """Return the latched URDF string published on a ``std_msgs/String`` topic."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from std_msgs.msg import String

    # Reuse the caller's node when given; otherwise spin up a temporary context.
    owns_context = node is None
    if owns_context:
        rclpy.init()
        node = Node('urdf_to_mjcf')

    # robot_state_publisher latches the description (transient-local), so a late
    # subscriber still receives it.
    qos = QoSProfile(
        depth=1,
        history=QoSHistoryPolicy.KEEP_LAST,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )
    inbox: list[str] = []
    subscription = node.create_subscription(String, topic, lambda msg: inbox.append(msg.data), qos)

    deadline = node.get_clock().now().nanoseconds + int(timeout_s * 1e9)
    while not inbox and node.get_clock().now().nanoseconds < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_subscription(subscription)
    if owns_context:
        node.destroy_node()
        rclpy.shutdown()

    if not inbox:
        raise TimeoutError(f"No robot description on '{topic}' within {timeout_s:.0f}s")
    urdf = inbox[0]
    if not urdf.strip():
        raise ValueError(f"Empty robot description received on '{topic}'")
    return urdf


def urdf_text_to_mjcf(
    urdf_text: str,
    no_ros2_control: bool = False,
    base_dir: Path | None = None,
    mesh_dir: Path | None = None,
) -> str:
    """
    Convert a URDF string with mujoco specific tags to MJCF text.

    ``mesh_dir`` receives the OBJ conversions of meshes MuJoCo cannot load; it is required
    only when there are any.
    """
    # Parse the URDF into an XML Element tree
    urdf = parse_xml(urdf_text, 'robot URDF')
    # Set aside the custom <mujoco reference> blocks
    reference_blocks = _extract_reference_blocks(urdf)
    # Fold the reference-less <mujoco> blocks into one
    reference_less_block = _fold_reference_less_blocks(urdf)
    # Pull global plugins out (they segfault the compile)
    global_plugins = _extract_global_plugins(reference_less_block)
    # Make all asset paths absolute
    resolve_asset_paths(urdf, base_dir)
    # MuJoCo only loads STL, OBJ and MSH meshes
    _convert_unsupported_meshes(urdf, mesh_dir)

    # Compile the plain URDF into MJCF xml Element tree
    mjcf = _compile_to_mjcf(urdf)
    # Merge back the reference-less <mujoco> blocks
    merge_model_sections(mjcf, reference_less_block)

    # Apply each <mujoco reference> block
    for block in reference_blocks:
        _apply_reference_block(mjcf, block)

    # Host each engine plugin on a body
    _attach_global_plugins(mjcf, global_plugins)
    # Optionally drop the ros2_control plugin
    if no_ros2_control:
        strip_plugin(mjcf, 'mujoco.ros2_control')
    # Declare the plugins before use
    _declare_plugins(mjcf)
    # Hide collision geoms in the mujoco viewer
    _hide_collision_geoms(mjcf)

    LOGGER.info('converted URDF (%d reference blocks)', len(reference_blocks))
    # Serialize the model back to text
    return serialize_mjcf(mjcf)


def write_mjcf(mjcf_text: str, output_path: Path) -> Path:
    """Write MJCF text to ``output_path`` (creating parents) and return the path."""
    if not mjcf_text.strip():
        raise ValueError('refusing to write empty MJCF')
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(mjcf_text)
    if output_path.stat().st_size == 0:
        raise RuntimeError(f'MJCF write produced no output at {output_path}')
    LOGGER.info(f'wrote robot MJCF to {output_path}')
    return output_path


def _extract_reference_blocks(urdf: Element) -> list[Element]:
    """Remove and return the ``<mujoco reference="...">`` post-compile customization blocks."""
    blocks = [block for block in urdf if block.tag == MUJOCO_TAG and REFERENCE in block.attrib]
    for block in blocks:
        urdf.remove(block)
    return blocks


def _fold_reference_less_blocks(urdf: Element) -> Element:
    """Fold the reference-less ``<mujoco>`` blocks into one and pin its compiler flags."""
    # MuJoCo allows only one reference-less <mujoco>, so merge blocks from separate xacros.
    blocks = [block for block in urdf if block.tag == MUJOCO_TAG and REFERENCE not in block.attrib]
    reference_less_block = blocks[0] if blocks else ElementTree.SubElement(urdf, MUJOCO_TAG)
    for block in blocks[1:]:
        for child in list(block):
            merge_element(reference_less_block, child)
        urdf.remove(block)

    # Pin compiler flags so meshes and fixed-joint mounts survive the round-trip.
    compiler = get_or_create_child(reference_less_block, 'compiler')
    compiler.set('strippath', 'false')  # keep absolute mesh paths
    compiler.set('discardvisual', 'false')  # keep visual meshes
    compiler.set('fusestatic', 'false')  # don't weld fixed joints (drops mount transform)
    return reference_less_block


def _extract_global_plugins(reference_less_block: Element) -> list[Element]:
    """Remove and return the block's global engine ``<plugin>`` blocks, which must not compile."""
    # Two plugins on one body segfault the compile; host them separately afterward.
    plugins = reference_less_block.findall('plugin')
    for plugin in plugins:
        reference_less_block.remove(plugin)
    return plugins


def _convert_unsupported_meshes(urdf: Element, mesh_dir: Path | None) -> None:
    """Replace each visual or collision with a mesh MuJoCo cannot load by one copy per colour."""
    for link in urdf.iter('link'):
        for element in [child for child in link if child.tag in ('visual', 'collision')]:
            mesh = element.find('geometry/mesh')
            filename = mesh.get('filename') if mesh is not None else None
            if not filename or Path(filename).suffix.lower() in MUJOCO_MESH_FORMATS:
                continue
            if mesh_dir is None:
                raise ValueError(
                    f"mesh '{filename}' must be converted to OBJ, which needs an output directory"
                )
            _replace_with_mesh_parts(
                link, element, _convert_mesh_to_obj_parts(Path(filename), mesh_dir)
            )


def _replace_with_mesh_parts(link: Element, element: Element, parts: list[MeshPart]) -> None:
    """
    Replace ``element`` in ``link`` with one copy per part.

    A visual without its own material takes the part colour.
    """
    index = list(link).index(element)
    link.remove(element)
    for offset, part in enumerate(parts):
        copy = deepcopy(element)
        copy.find('geometry/mesh').set('filename', str(part.path))
        if len(parts) > 1 and copy.get('name'):
            copy.set('name', f'{copy.get("name")}_{offset}')
        if copy.tag == 'visual' and copy.find('material') is None:
            material = ElementTree.SubElement(copy, 'material', {'name': part.path.stem})
            ElementTree.SubElement(material, 'color', {'rgba': part.rgba})
        link.insert(index + offset, copy)


def _convert_mesh_to_obj_parts(source: Path, mesh_dir: Path) -> list[MeshPart]:
    """Return ``source`` as one OBJ per colour in ``mesh_dir``, converted once per content."""
    import trimesh

    if not source.is_file():
        raise FileNotFoundError(f'mesh not found: {source}')
    digest = hashlib.sha256(source.read_bytes()).hexdigest()[:16]
    # Written last, so its presence means every part of this conversion is on disk.
    manifest = mesh_dir / f'{source.stem}-{digest}.json'
    if manifest.is_file():
        return [
            MeshPart(mesh_dir / entry['file'], entry['rgba'])
            for entry in json.loads(manifest.read_text())
        ]

    try:
        scene = trimesh.load(source, force='scene')
    except NotImplementedError as error:
        supported = ', '.join(sorted(trimesh.available_formats()))
        raise ValueError(
            f"mesh '{source}': MuJoCo loads {', '.join(sorted(MUJOCO_MESH_FORMATS))} "
            f'and this format cannot be converted (convertible: {supported})'
        ) from error
    # Bake the scene graph (COLLADA node transforms and unit scale) into parts in the file's frame.
    meshes_by_colour: dict[tuple[int, ...], list[trimesh.Trimesh]] = {}
    for part in scene.dump(concatenate=False):
        if isinstance(part, trimesh.Trimesh) and not part.is_empty:
            meshes_by_colour.setdefault(_get_part_colour(part), []).append(part)
    if not meshes_by_colour:
        raise ValueError(f'mesh has no geometry: {source}')

    mesh_dir.mkdir(parents=True, exist_ok=True)
    parts = []
    for index, (colour, meshes) in enumerate(meshes_by_colour.items()):
        target = mesh_dir / f'{source.stem}-{digest}-{index}.obj'
        # Write then rename, so a concurrent conversion never sees a partial file.
        partial = target.with_suffix(f'.{os.getpid()}.partial')
        trimesh.util.concatenate(meshes).export(partial, file_type='obj', include_texture=False)
        partial.replace(target)
        parts.append(MeshPart(target, ' '.join(f'{channel / 255:.4g}' for channel in colour)))
    partial = manifest.with_suffix(f'.{os.getpid()}.partial')
    partial.write_text(
        json.dumps([{'file': part.path.name, 'rgba': part.rgba} for part in parts], indent=2)
    )
    partial.replace(manifest)
    LOGGER.info(
        f"converted mesh '{source}' into {len(parts)} single-colour OBJ files in '{mesh_dir}'"
    )
    return parts


def _get_part_colour(part: 'trimesh.Trimesh') -> tuple[int, ...]:
    """Return a mesh part's RGBA (0-255): its material's main colour, else its own colour."""
    material = getattr(part.visual, 'material', None)
    colour = material.main_color if material is not None else part.visual.main_color
    return tuple(int(channel) for channel in colour)


def _compile_to_mjcf(urdf: Element) -> Element:
    """Compile the plain URDF with MuJoCo and return the MJCF as an XML tree."""
    import mujoco

    spec = mujoco.MjSpec.from_string(ElementTree.tostring(urdf, encoding='unicode'))
    spec.compile()
    return ElementTree.fromstring(spec.to_xml())


def _apply_reference_block(mjcf: Element, block: Element) -> None:
    """Layer one ``<mujoco reference="TARGET">`` block onto the compiled model."""
    target = block.attrib[REFERENCE]
    for child in block:
        if child.tag == 'joint':
            find_element(mjcf, 'joint', target, required=True).attrib.update(child.attrib)
        elif child.tag in ('geom_collision', 'geom_visual'):
            _tune_geoms(mjcf, target, child, visual=child.tag == 'geom_visual')
        elif child.tag == 'actuator':
            _add_actuator(mjcf, target, child)
        elif child.tag == 'sensor':
            _add_sensor(mjcf, target, child)
        elif child.tag == 'freejoint':
            _add_freejoint(mjcf, target, child)
        elif child.tag in ('plugin', 'camera', 'body'):
            find_element(mjcf, 'body', target, required=True).append(child)
        else:
            raise ValueError(f"<mujoco reference='{target}'>: unsupported tag <{child.tag}>")


def _add_actuator(mjcf: Element, joint_name: str, element: Element) -> None:
    """Add an actuator driving the joint; the ``type`` becomes the element tag."""
    find_element(mjcf, 'joint', joint_name, required=True)
    if 'type' not in element.attrib:
        raise ValueError(f"<mujoco reference='{joint_name}'>: <actuator> needs a 'type' attribute")
    actuator_type = element.attrib['type']
    # Pass every other attribute through, so any MuJoCo actuator type works.
    attributes = {
        'name': element.get('name', f'{joint_name}_{actuator_type}'),
        'joint': joint_name,
        **_get_passthrough_attributes(element, 'type', 'name'),
    }
    ElementTree.SubElement(get_or_create_child(mjcf, 'actuator'), actuator_type, attributes)


def _add_sensor(mjcf: Element, body_name: str, element: Element) -> None:
    """Add a sensor on the body's site; the ``type`` becomes the tag."""
    body = find_element(mjcf, 'body', body_name, required=True)
    if 'type' not in element.attrib:
        raise ValueError(f"<mujoco reference='{body_name}'>: <sensor> needs a 'type' attribute")
    sensor_type = element.attrib['type']
    name = element.get('name', body_name)
    # Sensors anchor to a per-body site; create it once if absent.
    site = f'{body_name}_site'
    get_or_create_child(body, 'site', site)
    # gpu_lidar is the one non-native type: emitted as companion-node config, not a MuJoCo sensor.
    if sensor_type == GPU_LIDAR:
        _add_gpu_lidar(mjcf, name, site, element)
        return
    if sensor_type == IMU:
        _add_imu(mjcf, name, site, element)
        return
    attributes = {
        'name': name,
        'site': site,
        **_get_passthrough_attributes(element, 'type', 'name'),
    }
    ElementTree.SubElement(get_or_create_child(mjcf, 'sensor'), sensor_type, attributes)


def _add_gpu_lidar(mjcf: Element, name: str, site: str, element: Element) -> None:
    """Emit companion-node LiDAR config; MuJoCo has no native GPU LiDAR."""
    # A ROS 2 node reads this <custom><text> and ray-traces the scan.
    options = ' '.join(
        f'{key}={value}'
        for key, value in _get_passthrough_attributes(element, 'type', 'name').items()
    )
    text = ElementTree.SubElement(
        get_or_create_child(mjcf, 'custom'), 'text', {'name': f'lidar_{name}'}
    )
    text.set('data', f'site={site} {options}'.strip())


def _add_imu(mjcf: Element, name: str, site: str, element: Element) -> None:
    """Back an IMU with native accelerometer + gyro sensors and emit its companion-node config."""
    sensors = get_or_create_child(mjcf, 'sensor')
    ElementTree.SubElement(sensors, 'accelerometer', {'name': f'{name}_accel', 'site': site})
    ElementTree.SubElement(sensors, 'gyro', {'name': f'{name}_gyro', 'site': site})
    options = ' '.join(
        f'{key}={value}'
        for key, value in _get_passthrough_attributes(element, 'type', 'name').items()
    )
    text = ElementTree.SubElement(
        get_or_create_child(mjcf, 'custom'), 'text', {'name': f'imu_{name}'}
    )
    text.set('data', f'accel={name}_accel gyro={name}_gyro {options}'.strip())


def _add_freejoint(mjcf: Element, body_name: str, element: Element) -> None:
    """Insert a ``<freejoint>`` after the body's inertial."""
    body = find_element(mjcf, 'body', body_name, required=True)
    # MuJoCo only allows free joints on direct children of <worldbody>.
    worldbody = mjcf.find('worldbody')
    if worldbody is None or body not in list(worldbody):
        raise ValueError(
            f"<mujoco reference='{body_name}'>: <freejoint> target must be a top-level body"
        )
    freejoint = Element('freejoint')
    if 'name' in element.attrib:
        freejoint.set('name', element.attrib['name'])
    body.insert(
        1 if body.find('inertial') is not None else 0, freejoint
    )  # after inertial, before geoms


def _tune_geoms(mjcf: Element, body_name: str, element: Element, *, visual: bool) -> None:
    """Merge ``element``'s attributes onto the body's collision or visual geoms."""
    kind = 'visual' if visual else 'collision'
    # Visual geoms don't collide (contype/conaffinity 0). Fail if the body has none.
    geoms = [
        geom
        for geom in find_element(mjcf, 'body', body_name, required=True).findall('geom')
        if _is_visual_geom(geom) == visual
    ]
    if not geoms:
        raise ValueError(f"<mujoco reference='{body_name}'>: body has no {kind} geom to tune")
    for geom in geoms:
        geom.attrib.update(element.attrib)


def _attach_global_plugins(mjcf: Element, plugins: list[Element]) -> None:
    """Attach each reference-less ``<plugin>`` to its own dedicated body."""
    if not plugins:
        return
    worldbody = mjcf.find('worldbody')
    if worldbody is None:
        raise ValueError('no <worldbody> to attach the global <mujoco> plugins to')
    existing_body_names = {body.get('name') for body in worldbody.iter('body') if body.get('name')}
    # One plugin per body, so each gets its own host body (target body comes from config).
    for plugin in plugins:
        host_body = ElementTree.SubElement(
            worldbody, 'body', {'name': _get_unique_plugin_host_name(plugin, existing_body_names)}
        )
        host_body.append(plugin)


def _get_unique_plugin_host_name(plugin: Element, existing_body_names: set[str]) -> str:
    """Return a unique body name for a plugin host, derived from the plugin name."""
    base_name = f'{(plugin.get("plugin") or "plugin").rsplit(".", 1)[-1]}_plugin'
    name = base_name
    index = 1
    while name in existing_body_names:
        name = f'{base_name}_{index}'
        index += 1
    existing_body_names.add(name)
    return name


def _declare_plugins(mjcf: Element) -> None:
    """Declare every instantiated plugin once in a single ``<extension>`` block."""
    worldbody = mjcf.find('worldbody')
    if worldbody is None:
        return
    names: list[str] = []
    for plugin in worldbody.iter('plugin'):
        name = plugin.get('plugin')
        if name is not None and name not in names:
            names.append(name)
    if not names:
        return
    extension = Element('extension')
    for name in names:
        ElementTree.SubElement(extension, 'plugin', {'plugin': name})
    _insert_before_worldbody(mjcf, extension)


def _hide_collision_geoms(mjcf: Element) -> None:
    """Move colliding geoms into group 3 so the viewer hides them by default."""
    for geom in mjcf.iter('geom'):
        if not _is_visual_geom(geom):
            geom.set('group', '3')


def _get_passthrough_attributes(element: Element, *exclude: str) -> dict[str, str]:
    """Return ``element``'s attributes minus ``exclude``, for pass-through to MJCF."""
    return {key: value for key, value in element.attrib.items() if key not in exclude}


def _is_visual_geom(geom: Element) -> bool:
    """Return True if the geom is visual-only: contype and conaffinity both 0 (never collides)."""
    return geom.get('contype', '1') == '0' and geom.get('conaffinity', '1') == '0'


def _insert_before_worldbody(mjcf: Element, element: Element | None) -> None:
    """Insert an element just before ``<worldbody>`` (no-op if ``element`` is None)."""
    if element is None:
        return
    worldbody = mjcf.find('worldbody')
    index = list(mjcf).index(worldbody) if worldbody is not None else len(mjcf)
    mjcf.insert(index, element)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--path', type=Path, help='URDF or xacro file to convert')
    source.add_argument(
        '--topic',
        nargs='?',
        const=DEFAULT_TOPIC,
        help=f'robot_description topic to read (default: {DEFAULT_TOPIC})',
    )
    parser.add_argument('-o', '--output', type=Path, required=True, help='MJCF output file')
    parser.add_argument(
        '--topic-timeout',
        type=float,
        default=TOPIC_TIMEOUT_S,
        help='Topic wait timeout in seconds',
    )
    parser.add_argument(
        '--no-ros2-control',
        action='store_true',
        help='Drop the mujoco.ros2_control plugin from generated MJCF',
    )
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format='%(name)s: %(message)s')
    convert_urdf_to_mjcf(
        urdf_path=args.path,
        topic=None if args.path is not None else (args.topic or DEFAULT_TOPIC),
        timeout_s=args.topic_timeout,
        output_path=args.output,
        no_ros2_control=args.no_ros2_control,
    )


if __name__ == '__main__':
    main()
