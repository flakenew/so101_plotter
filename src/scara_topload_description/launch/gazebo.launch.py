"""Launch Gazebo Harmonic, the SCARA URDF and ROS 2 bridge."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def startup(context):
    share=Path(get_package_share_directory('scara_topload_description'))
    urdf=share/'urdf'/'robot.urdf'
    world=share/'worlds'/'scara_a4.sdf'
    resources=[str(share.parent)]
    old=os.environ.get('GZ_SIM_RESOURCE_PATH')
    if old:
        resources.append(old)
    cmd=['gz','sim','-r']
    if LaunchConfiguration('headless').perform(context).lower()=='true':
        cmd.append('-s')
    cmd.append(str(world))
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',os.pathsep.join(resources)),
        ExecuteProcess(cmd=cmd,output='screen'),
        Node(package='ros_gz_sim',executable='create',output='screen',
             arguments=['-world','scara_a4','-name','scara_topload','-file',str(urdf)]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='scara_gz_bridge',
             parameters=[{'config_file':str(share/'config'/'bridge.yaml')}],output='screen'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':urdf.read_text(),'use_sim_time':True}],
             remappings=[('joint_states','/scara_topload/joint_states')],output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless',default_value='false',choices=['true','false']),
        OpaqueFunction(function=startup),
    ])
