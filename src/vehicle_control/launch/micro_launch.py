"""Start or reuse the MCU agent, resetting a newly started MCU connection."""

import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start_micro(context):
    context.extend_globals({'micro_startup': {'ready': False}})
    running = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '1'],
                             capture_output=True, text=True, check=True, timeout=10)
    # The agent exposes the MCU node, not a /micro_ros_agent ROS node.
    if '/MXcarkit' in running.stdout.splitlines():
        context.locals.micro_startup.update(ready=True)
        return [LogInfo(msg='Reusing the existing MCU connection; reset skipped.')]

    agent = Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
                 arguments=['serial', '-b', '921600', '--dev', '/dev/stm32_nucleo'], output='screen')
    # Timers capture locals by value; share the mutable startup state across them.
    ready = [LogInfo(msg='MCU startup complete.'),
             OpaqueFunction(function=lambda context: context.locals.micro_startup.update(ready=True))]
    reset = ExecuteProcess(cmd=['reset_micro'], name='reset_micro', output='screen')

    def reset_finished(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason=f'MCU reset failed with exit code {event.returncode}'))]
        return ready

    startup = [reset] if LaunchConfiguration('reset_micro').perform(context).lower() == 'true' else ready
    return [
        RegisterEventHandler(OnProcessExit(target_action=reset, on_exit=reset_finished)),
        RegisterEventHandler(OnProcessExit(target_action=agent, on_exit=[EmitEvent(event=Shutdown(reason='micro_ros_agent exited'))])),
        RegisterEventHandler(OnProcessStart(target_action=agent, on_start=[TimerAction(period=1.0, actions=startup)])),
        agent,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('reset_micro', default_value='true', description='Reset a newly started MCU connection through J-Link'),
        OpaqueFunction(function=_start_micro),
    ])
