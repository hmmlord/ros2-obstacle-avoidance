from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    sim = Node(package="obstacle_avoider", executable="sim_world", name="sim_world",
               output="screen", parameters=[{"duration": 60.0}])
    avoider = Node(package="obstacle_avoider", executable="avoider", name="obstacle_avoider",
                   output="screen")
    # Stop everything when the simulation finishes.
    stop_all = RegisterEventHandler(OnProcessExit(target_action=sim,
                                                  on_exit=[EmitEvent(event=Shutdown())]))
    return LaunchDescription([sim, avoider, stop_all])
