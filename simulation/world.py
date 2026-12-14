"""Generate the mixed arena: a 19 m x 7.6 m walled room with eight obstacle lanes."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

from simulation.scenario import GOAL_X

# One colour per lane: belt1, belt2, shm1, shm2, arc, stop_go, arc2, vary.
OBSTACLE_COLORS = (
    '0.94 0.31 0.08 1',
    '0.84 0.11 0.20 1',
    '0.95 0.72 0.08 1',
    '0.56 0.76 0.12 1',
    '0.10 0.53 0.23 1',
    '0.08 0.74 0.95 1',
    '0.22 0.28 0.76 1',
    '0.87 0.20 0.59 1',
)


def element(parent, tag, value=None, **attributes):
    item = ET.SubElement(parent, tag, attributes)
    item.text = value
    return item


def body(parent, shape, dimensions, color):
    for kind in ('collision', 'visual'):
        part = element(parent, kind, name=kind)
        geometry = element(element(part, 'geometry'), shape)
        for key, value in dimensions.items():
            element(geometry, key, value)
        if kind == 'visual':
            material = element(part, 'material')
            element(material, 'ambient', color)
            element(material, 'diffuse', color)


def fixed_box(world, name, pose, size, color='0.76 0.76 0.76 1'):
    model = element(world, 'model', name=name)
    element(model, 'static', 'true')
    element(model, 'pose', pose)
    link = element(model, 'link', name='body')
    body(link, 'box', {'size': size}, color)


def finish_line(world, goal_x):
    model = element(world, 'model', name='finish_line')
    element(model, 'static', 'true')
    element(model, 'pose', f'{goal_x} 0 0.002 0 0 0')
    link = element(model, 'link', name='checkerboard')
    tile = 0.24
    rows, columns = 3, 12
    for row in range(rows):
        for column in range(columns):
            visual = element(link, 'visual', name=f'tile_{row}_{column}')
            x = (row - (rows - 1) / 2) * tile
            y = (column - (columns - 1) / 2) * tile
            element(visual, 'pose', f'{x:.3f} {y:.3f} 0 0 0 0')
            shape = element(element(visual, 'geometry'), 'box')
            element(shape, 'size', f'{tile} {tile} 0.004')
            material = element(visual, 'material')
            color = '0.96 0.96 0.96 1' if (row + column) % 2 == 0 else '0.03 0.03 0.03 1'
            element(material, 'ambient', color)
            element(material, 'diffuse', color)


def write_world(target):
    from simulation.mixed_motion import add_model, positions

    root = ET.Element('sdf', version='1.9')
    world = element(root, 'world', name='crowd')
    for filename, classname in [
        ('physics', 'Physics'), ('contact', 'Contact'), ('user-commands', 'UserCommands'),
        ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
        ('imu', 'Imu'),
    ]:
        plugin = element(world, 'plugin', filename=f'gz-sim-{filename}-system',
                         name=f'gz::sim::systems::{classname}')
        if classname == 'Sensors':
            element(plugin, 'render_engine', 'ogre2')
    fixed_box(world, 'floor', '7.5 0 -0.06 0 0 0', '19 7.6 0.12', '0.84 0.84 0.84 1')
    finish_line(world, GOAL_X)
    for label, pose, size in [
        ('north', '7.5 3.75 0.45 0 0 0', '19 0.14 0.9'),
        ('south', '7.5 -3.75 0.45 0 0 0', '19 0.14 0.9'),
        ('east', '16.93 0 0.45 0 0 0', '0.14 7.6 0.9'),
        ('west', '-1.93 0 0.45 0 0 0', '0.14 7.6 0.9'),
    ]:
        fixed_box(world, label, pose, size)
    light = element(world, 'light', name='sun', type='directional')
    element(light, 'pose', '0 0 5 0 0 0')
    element(light, 'direction', '-0.4 0.1 -1')
    element(light, 'diffuse', '0.9 0.9 0.9 1')
    for name, xy in positions(0.).items():
        add_model(world, name, xy)
    ET.indent(root)
    ET.ElementTree(root).write(target, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', type=Path)
    write_world(parser.parse_args().target)
