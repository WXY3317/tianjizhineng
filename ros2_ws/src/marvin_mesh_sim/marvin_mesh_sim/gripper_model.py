"""Approximate two-jaw grippers mounted at the joint-seven flanges."""
import xml.etree.ElementTree as ET


def with_grippers(urdf):
    robot = ET.fromstring(urdf)
    joints = robot.findall('joint')

    def remove_subtree(parent):
        for joint in joints:
            if joint.find('parent').get('link') != parent:
                continue
            child = joint.find('child').get('link')
            remove_subtree(child)
            robot.remove(joint)
            robot.remove(robot.find(f"link[@name='{child}']"))

    def box(name, size, xyz):
        link = ET.SubElement(robot, 'link', name=name)
        for tag in ('visual', 'collision'):
            element = ET.SubElement(link, tag)
            ET.SubElement(element, 'origin', xyz=xyz)
            geometry = ET.SubElement(element, 'geometry')
            ET.SubElement(geometry, 'box', size=size)
            if tag == 'visual':
                material = ET.SubElement(element, 'material', name='gripper_dark')
                ET.SubElement(material, 'color', rgba='0.13 0.14 0.16 1')

    def connect(name, parent, child, kind, xyz):
        joint = ET.SubElement(robot, 'joint', name=name, type=kind)
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=child)
        ET.SubElement(joint, 'origin', xyz=xyz)
        return joint

    for flange, side in (('flange_L', 'left'), ('flange_R', 'right')):
        remove_subtree(flange)
        base = f'{side}_gripper_base'
        box(base, '0.074 0.055 0.105', '0 0 0.0525')
        # Both flange faces point along local -Y. The jaws extend along tool +Z.
        mount = connect(f'{base}_mount', flange, base, 'fixed', '0 0 0')
        mount.find('origin').set('rpy', '1.5707963267948966 0 0')
        for jaw, sign in (('positive', 1), ('negative', -1)):
            name = f'{side}_gripper_{jaw}'
            box(f'{name}_link', '0.018 0.021 0.115', '0 0 0.0575')
            joint = connect(name, base, f'{name}_link', 'prismatic',
                            f'{sign * 0.009} 0 0.105')
            ET.SubElement(joint, 'axis', xyz=f'{sign} 0 0')
            ET.SubElement(joint, 'limit', lower='0', upper='0.049', effort='50', velocity='0.06')
    return ET.tostring(robot, encoding='unicode')
