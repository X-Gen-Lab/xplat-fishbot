"""Resolve C inputs from the same product as IDF, then compile reference frames."""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

here = Path(__file__).resolve().parent
root = here.parents[2]
sys.path.insert(0, str(root / 'scripts'))
from layout import inspect_tree


def model(directory, config, simulated):
    tree = ET.parse(here / 'urdf/reference.urdf')
    robot = tree.getroot()
    name = 'simulation' if simulated else 'reference'
    robot.set('name', f'fishbot_v4_{name}')
    radius = config['simulation']['radius_m']
    track = config['calibration']['track_m']
    length = config['calibration']['wheelbase_m']
    sonar_x = config['simulation']['sonar_offset_m']
    robot.find("joint[@name='mount_sonar_link']/origin").set('xyz', f'{sonar_x} 0 0.09')
    for corner in ('fl', 'fr', 'rl', 'rr'):
        x = length / 2 if corner[0] == 'f' else -length / 2
        y = track / 2 if corner[1] == 'l' else -track / 2
        link = ET.SubElement(robot, 'link', name='wheel_' + corner)
        visual = ET.SubElement(link, 'visual')
        ET.SubElement(visual, 'origin', rpy='1.5707963 0 0')
        ET.SubElement(ET.SubElement(visual, 'geometry'), 'cylinder', length='.03', radius=str(radius))
        joint = ET.SubElement(robot, 'joint', name='hub_' + corner,
                              type='continuous' if simulated else 'fixed')
        ET.SubElement(joint, 'parent', link='base_link')
        ET.SubElement(joint, 'child', link='wheel_' + corner)
        ET.SubElement(joint, 'origin', xyz=f'{x} {y} {radius}')
        if simulated:
            ET.SubElement(joint, 'axis', xyz='0 1 0')
    directory.mkdir(exist_ok=True)
    ET.indent(tree)
    tree.write(directory / (name + '.urdf'), encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    modules = inspect_tree(root)
    config = json.loads((root / 'config/product.json').read_text())
    for simulated in (False, True):
        model(Path(sys.argv[1]) / 'urdf', config, simulated)
    print(';'.join(str(root / 'components' / lib / source)
                   for lib in ('motion', 'control', 'sensing')
                   for source in modules['chassis.' + lib]['sources']))
