import os
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
import launch

def generate_launch_description():
    pkg_balancing_bot = get_package_share_directory('balancing_bot')
    
    # Resolve absolute paths for meshes in the world file to fix /tmp execution issues
    world_template_path = os.path.join(pkg_balancing_bot, 'worlds', 'balance_world.wbt')
    mesh_dir_path = os.path.join(pkg_balancing_bot, 'resource', 'robot_assets', 'meshes')
    
    # We must use forward slashes for Webots URLs, even on Windows
    mesh_dir_url = mesh_dir_path.replace('\\', '/')
    
    with open(world_template_path, 'r') as f:
        world_content = f.read()
        
    world_content = world_content.replace('MESH_DIR', mesh_dir_url)
    
    # Write the resolved world to a temporary file
    resolved_world_fd, resolved_world_path = tempfile.mkstemp(suffix='.wbt')
    with os.fdopen(resolved_world_fd, 'w') as f:
        f.write(world_content)
    
    webots = WebotsLauncher(world=resolved_world_path)
    
    urdf_path = os.path.join(pkg_balancing_bot, 'resource', 'balancer.urdf')

    balancer_driver = WebotsController(
        robot_name='balancer',
        namespace='balancer',
        parameters=[{'robot_description': urdf_path}]
    )
    
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()
        
    rsp = Node(
        package='robot_state_publisher', 
        executable='robot_state_publisher', 
        output='screen', 
        namespace='balancer', 
        parameters=[{'robot_description': robot_desc}]
    )

    return LaunchDescription([
        webots,
        rsp,
        balancer_driver,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])
