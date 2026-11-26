"""MoveIt planning with simulated ros2_control hardware."""
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

JOINTS = ['shoulder', 'elbow', 'wrist', 'table_rotation']

def generate_launch_description():
    root = Path(get_package_share_directory('cnc_painter_description'))
    return LaunchDescription(painter_actions(root))


def painter_actions(root, hardware_bridge=None):
    model = ET.parse(root / 'painter.urdf').getroot()
    simulation = hardware_bridge is None
    max_velocity = 1.0 if simulation else 0.25
    max_acceleration = 2.0 if simulation else 0.5
    default_scaling = 1.0 if simulation else 0.1
    if simulation:
        for joint in model.findall('joint'):
            if joint.get('name') in JOINTS:
                joint.find('limit').set('velocity', str(max_velocity))
    # Resolve locally before sending the same description to RViz and MoveIt.
    package_uri = 'package://cnc_painter_description/'
    for mesh in model.findall('.//mesh'):
        uri = mesh.attrib['filename']
        if uri.startswith(package_uri):
            path = root / uri[len(package_uri):]
            if not path.is_file():
                raise FileNotFoundError(f'Missing painter mesh: {path}')
            mesh.set('filename', path.resolve().as_uri())
    if simulation:
        control = ET.SubElement(model, 'ros2_control', name='PainterSimulation', type='system')
        hw = ET.SubElement(control, 'hardware')
        ET.SubElement(hw, 'plugin').text = 'mock_components/GenericSystem'
        for name in JOINTS:
            joint = ET.SubElement(control, 'joint', name=name)
            ET.SubElement(joint, 'command_interface', name='position')
            ET.SubElement(joint, 'state_interface', name='position')
            ET.SubElement(joint, 'state_interface', name='velocity')
    desc = {'robot_description': ET.tostring(model, encoding='unicode')}
    semantic = {'robot_description_semantic': (root / 'painter.srdf').read_text()}
    kinematics = {'robot_description_kinematics': {'arm': {
        'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
        'kinematics_solver_timeout': 0.05}}}
    groups = ['arm', 'table', 'painter']
    planner = {'planning_plugin': 'ompl_interface/OMPLPlanner',
               'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization',
               'planner_configs': {'RRTConnect': {'type': 'geometric::RRTConnect'}}}
    planner.update({g: {'planner_configs': ['RRTConnect']} for g in groups})
    pipeline = {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': planner}
    limits = {'robot_description_planning': {
        'default_velocity_scaling_factor': default_scaling,
        'default_acceleration_scaling_factor': default_scaling,
        'joint_limits': {
            joint: {'has_velocity_limits': True, 'max_velocity': max_velocity,
                    'has_acceleration_limits': True, 'max_acceleration': max_acceleration}
            for joint in JOINTS
        },
    }}
    controller = {'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
                  'moveit_simple_controller_manager': {'controller_names': ['painter_controller'],
                  'painter_controller': {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                                         'default': True, 'joints': JOINTS}}}
    def node(pkg, exe, **kw):
        return Node(package=pkg, executable=exe, output='screen', **kw)
    execution = [hardware_bridge] if hardware_bridge is not None else [
        node('controller_manager', 'ros2_control_node', parameters=[desc, str(root / 'controllers.yaml')]),
        *[node('controller_manager', 'spawner', arguments=[n, '--controller-manager-timeout', '90'])
          for n in ['joint_state_broadcaster', 'painter_controller']],
    ]
    return [
        node('robot_state_publisher', 'robot_state_publisher', parameters=[desc]),
        *execution,
        node('moveit_ros_move_group', 'move_group', parameters=[desc, semantic, kinematics, pipeline, limits, controller,
             {'publish_robot_description_semantic': True}]),
        node('rviz2', 'rviz2', arguments=['-d', str(root / 'painter.rviz')],
             parameters=[desc, semantic, kinematics, pipeline, limits])
    ]
