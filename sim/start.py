import argparse
from pathlib import Path
import re
import shlex
import sys
import time

HERE = Path(__file__).resolve().parent
KEY_TIMEOUT = 0.6  # Terminal key-repeat delay is commonly about half a second.
LIDAR_RANGE = 2.0  # [m] simulated LIDAR range (TurtleBot3 LDS-01 model has 3.5 m)

# SLAM settings
SLAM = dict(
    use_sim_time=True, mode='mapping', odom_frame='odom', map_frame='map',
    # max_laser_range is set by slam_params(). SLAM gets the raw /scan: Karto scan matching uses
    # unfiltered points, so fake finite readings for no-return rays would corrupt the pose.
    # Free space seen by those rays is added to /map_nav by free_space_map.py instead.
    base_frame='base_footprint', scan_topic='/scan', resolution=0.05,
    min_laser_range=0.12, max_laser_range=2.0, throttle_scans=1,
    transform_publish_period=0.02, map_update_interval=1.0,
    minimum_time_interval=0.1, transform_timeout=0.5, tf_buffer_duration=30.0,
    minimum_travel_distance=0.05, minimum_travel_heading=0.05,
    check_min_dist_and_heading_precisely=True,
    use_scan_matching=True, do_loop_closing=True,
    # Trust odometry more: with a short LIDAR few hits are in range and scan matching alone
    # turns the pose by 10+ degrees (Karto defaults: 0.5 / 1.0 / 0.5 / 0.9).
    distance_variance_penalty=0.1, angle_variance_penalty=0.1,
    minimum_distance_penalty=0.2, minimum_angle_penalty=0.2,
)


def positive_number(value):
    number = float(value)
    if not 0 < number < float('inf'):
        raise argparse.ArgumentTypeError('Wartość musi być dodatnią, skończoną liczbą.')
    return number


def parse_args(argv=None, modes=('manual', 'goals', 'explore', 'keys'), default='manual',
               description='Burger + Gazebo + SLAM, bez colcon. Domyślny tryb: manual.',
               mode_help='manual: jazda ręczna; goals: cel w RViz; explore: eksploracja; keys: WASD'):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('mode', nargs='?', default=default, choices=list(modes), help=mode_help)
    parser.add_argument('--no-gui', action='store_true', help='Ukryj okno Gazebo; fizyka i sensory nadal działają.')
    parser.add_argument('--no-rviz', action='store_true', help='Nie uruchamiaj RViz.')
    parser.add_argument('--hardware-rendering', action='store_true', help='Nie wymuszaj renderowania na CPU.')
    parser.add_argument('--world', type=Path, default=HERE / 'room.sdf', help='Ścieżka świata SDF; domyślnie room.sdf.')
    parser.add_argument('--x', type=float, default=0.0, help='Początkowe X w metrach.')
    parser.add_argument('--y', type=float, default=0.0, help='Początkowe Y w metrach.')
    parser.add_argument('--speed', type=positive_number, default=0.15,
                        help='Limit jazdy w goals/explore lub prędkość WASD, m/s (maks. 0.22).')
    parser.add_argument('--turn', type=positive_number, default=0.7,
                        help='Limit skrętu w goals/explore lub skręt WASD, rad/s (maks. 2.84).')
    parser.add_argument('--frontier-strategy', choices=('utility', 'nearest'), default='utility',
                        help='Wybór granicy w explore: utility uwzględnia rozmiar i trasę (domyślnie), '
                             'nearest uwzględnia trasę i początkowy obrót robota.')
    parser.add_argument('--wifi', action='store_true',
                        help='Symulowany pomiar RSSI i mapa cieplna WiFi (/wifi/heatmap); wyniki w wifi_results/.')
    parser.add_argument('--ap', type=float, nargs=2, metavar=('X', 'Y'), default=[2.5, 2.0],
                        help='Pozycja routera WiFi we współrzędnych świata Gazebo, m; domyślnie 2.5 2.0.')
    parser.add_argument('--wall-loss', type=float, default=5.0, metavar='DB',
                        help='Tłumienie WiFi na ścianę (przeszkoda >= 0.9 m wysokości), dB; domyślnie 5.')
    parser.add_argument('--obstacle-loss', type=float, default=2.0, metavar='DB',
                        help='Tłumienie WiFi na niższą przeszkodę (meble), dB; domyślnie 2.')
    parser.add_argument('--locate-ap', action='store_true',
                        help='Szacuj pozycję routera z pomiarów RSSI (/wifi/ap_estimate); włącza --wifi.')
    parser.add_argument('--lidar-range', type=float, default=LIDAR_RANGE, metavar='M',
                        help=f'Zasięg symulowanego LIDAR-u, m; domyślnie {LIDAR_RANGE}. 3.5 = oryginalny LDS-01.')
    args = parser.parse_args(argv)
    if args.speed > 0.22 or args.turn > 2.84:
        parser.error('Dla Burgera użyj --speed <= 0.22 oraz --turn <= 2.84.')
    args.wifi = args.wifi or args.locate_ap
    if args.wall_loss < 0 or args.obstacle_loss < 0:
        parser.error('--wall-loss i --obstacle-loss muszą być >= 0 dB.')
    if not 0.3 <= args.lidar_range <= 30.0:
        parser.error('--lidar-range musi być w zakresie 0.3–30 m.')
    if args.wifi and args.mode == 'keys':
        parser.error('--wifi dodaj do polecenia symulacji (manual/goals/explore), nie do keys.')
    return args


def slam_params(args):
    '''SLAM settings matched to the simulated LIDAR range.'''
    return dict(SLAM, max_laser_range=float(args.lidar_range))


def frontier_standoff(lidar_range):
    '''Exploration stop distance before a frontier: inside LIDAR range, at most 1 m.'''
    return min(1.0, 0.5 * lidar_range)


def lidar_model_sdf(text, max_range):
    '''Robot model SDF with the LIDAR maximum range replaced.'''
    pattern = re.compile(r'(<range>\s*<min>[^<]*</min>\s*<max>)[^<]*(</max>)')
    out, count = pattern.subn(rf'\g<1>{float(max_range)}\g<2>', text)
    if count != 1:
        raise RuntimeError(f'Model robota: oczekiwano jednego zakresu LIDAR-u, znaleziono {count}.')
    return out


def bridge_arguments():
    data = [
        ('clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock'),
        ('joint_states', 'sensor_msgs/msg/JointState', 'gz.msgs.Model'),
        ('odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
        ('tf', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V'),
        ('scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan'),
        ('imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
    ]
    return [f'/{topic}@{ros}[{gz}' for topic, ros, gz in data] + [
        '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist',
    ]


class WASDControl:
    """Terminal controls"""
    def __init__(self, speed, turn, timeout=KEY_TIMEOUT):
        self.speed, self.turn, self.timeout = speed, turn, timeout
        self.linear, self.angular = 0.0, 0.0
        self.last_key_time = None
        self.quit = False
        self.escape_state = ''

    def stop(self):
        self.linear, self.angular = 0.0, 0.0
        self.last_key_time = None

    def feed(self, key, now):
        if key in ('\x03', '\x04'):
            self.stop()
            self.quit = True
            return
        if self.quit:
            return
        if key == '\x1b':
            self.stop()
            self.escape_state = 'escape'
            return
        if self.escape_state == 'escape':
            self.escape_state = 'sequence' if key in ('[', 'O') else ''
            return
        if self.escape_state == 'sequence':
            if '@' <= key <= '~':
                self.escape_state = ''
            return
        key = key.lower()
        if key == 'q':
            self.stop()
            self.quit = True
            return
        movement = {'w': (self.speed, 0.0), 's': (-self.speed, 0.0),
                    'a': (0.0, self.turn), 'd': (0.0, -self.turn)}
        if key in movement:
            self.linear, self.angular = movement[key]
            self.last_key_time = now
        else:
            self.stop()  # stop movement.

    def command(self, now):
        if self.last_key_time is None or now - self.last_key_time >= self.timeout:
            self.stop()
        return self.linear, self.angular


def run_keyboard(args):
    """Publish TwistStamped"""
    if not sys.stdin.isatty():
        print('WASD wymaga interaktywnego terminala Ubuntu.', file=sys.stderr)
        return 1
    import os
    import select
    import termios
    import tty
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import TwistStamped

    descriptor = sys.stdin.fileno()
    old_settings = termios.tcgetattr(descriptor)
    node, publisher = None, None
    control = WASDControl(args.speed, args.turn)

    def publish(linear, angular):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = linear, angular
        publisher.publish(msg)

    try:
        # Keep the context valid after Ctrl+C so the final STOP is still published.
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('wasd_teleop')
        publisher = node.create_publisher(TwistStamped, '/cmd_vel', 10)
        print(f'WASD: W przód | S tył | A/D obrót | SPACJA STOP | Q wyjście\n'
              f'Przytrzymuj klawisz. Prędkość: {args.speed:.2f} m/s, skręt: {args.turn:.2f} rad/s.\n', flush=True)
        tty.setcbreak(descriptor)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            ready, _, _ = select.select([descriptor], [], [], 0.05)
            if ready:
                data = os.read(descriptor, 64)
                if not data:
                    break
                for key in data.decode('utf-8', errors='ignore'):
                    control.feed(key, time.monotonic())
            publish(*control.command(time.monotonic()))
            if control.quit:
                break
    except KeyboardInterrupt:
        pass
    finally:
        # publish STOP before restoring the terminal
        try:
            if publisher is not None and rclpy.ok():
                for _ in range(3):
                    publish(0.0, 0.0)
                    rclpy.spin_once(node, timeout_sec=0.0)
                    time.sleep(0.02)
        finally:
            try:
                termios.tcsetattr(descriptor, termios.TCSADRAIN, old_settings)
            finally:
                if node is not None:
                    node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
    return 0


def build_launch(args):
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import (AppendEnvironmentVariable, EmitEvent, ExecuteProcess,
                                IncludeLaunchDescription, RegisterEventHandler,
                                SetEnvironmentVariable)
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown, matches_action
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import LifecycleNode, Node
    from launch_ros.event_handlers import OnStateTransition
    from launch_ros.events.lifecycle import ChangeState
    from lifecycle_msgs.msg import Transition

    tb3 = Path(get_package_share_directory('turtlebot3_gazebo'))
    gz = Path(get_package_share_directory('ros_gz_sim'))
    get_package_share_directory('slam_toolbox')
    world = args.world.expanduser().resolve()
    if not world.is_file():
        raise FileNotFoundError(f'Nie ma pliku świata: {world}')
    model = tb3 / 'models/turtlebot3_burger/model.sdf'
    if 'gz-sim-diff-drive-system' not in model.read_text(encoding='utf-8'):
        raise RuntimeError('Model pochodzi z Gazebo Classic. Potrzebny jest turtlebot3_gazebo dla Jazzy/Harmonic.')

    actions = [
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(tb3 / 'models')),
    ]
    if not args.hardware_rendering:
        actions.append(SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'))

    gz_args = '-r -v 3 ' + ('-s ' if args.no_gui else '') + shlex.quote(str(world))
    actions.extend([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz / 'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description':
                          (tb3 / 'urdf/turtlebot3_burger.urdf').read_text(encoding='utf-8')}],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=bridge_arguments(), parameters=[{'use_sim_time': True}], output='screen'),
    ])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'burger', '-z', '0.01', '-string',
                            lidar_model_sdf(model.read_text(encoding='utf-8'), args.lidar_range),
                            '-x', str(args.x), '-y', str(args.y)])
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace='', parameters=[slam_params(args)], output='screen')

    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_ACTIVATE))],
    ))
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE,
    ))
    free_space = ExecuteProcess(
        cmd=[sys.executable, str(HERE / 'free_space_map.py'), '--ros-args', '-p', 'use_sim_time:=true',
             '-p', f"free_range:={slam_params(args)['max_laser_range']}"], output='screen')
    after_spawn = [free_space, activate, slam, configure]
    if not args.no_rviz:
        after_spawn.append(Node(package='rviz2', executable='rviz2',
                                arguments=['-d', str(HERE / 'view.rviz')],
                                parameters=[{'use_sim_time': True}], output='screen'))
    if args.mode in ('goals', 'explore'):
        after_spawn.append(ExecuteProcess(
            cmd=[sys.executable, str(HERE / 'navigation.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', f'explore:={str(args.mode == "explore").lower()}',
                 '-p', f'frontier_strategy:={args.frontier_strategy}',
                 '-p', f'max_linear_vel:={args.speed}',
                 '-p', f'max_angular_vel:={args.turn}',
                 '-p', f'min_angular_vel:={-args.turn}',
                 '-p', f'frontier_standoff:={frontier_standoff(args.lidar_range)}',
                 '-p', 'map_topic:=/map_nav'], output='screen',
        ))
    if args.wifi:
        after_spawn.append(ExecuteProcess(
            cmd=[sys.executable, str(HERE / 'wifi_heatmap.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', f'world:={world}',
                 '-p', f'ap_x:={args.ap[0]:.4f}', '-p', f'ap_y:={args.ap[1]:.4f}',
                 '-p', f'spawn_x:={args.x:.4f}', '-p', f'spawn_y:={args.y:.4f}',
                 '-p', f'wall_loss:={args.wall_loss:.2f}', '-p', f'obstacle_loss:={args.obstacle_loss:.2f}',
                 '-p', f'locate_ap:={str(args.locate_ap).lower()}'], output='screen',
        ))

    def on_spawn_exit(event, _context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Nie udało się wstawić Burgera do świata.'))]
        return after_spawn

    actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=on_spawn_exit)))
    actions.append(spawn)
    return LaunchDescription(actions)


def main(argv=None):
    return run(parse_args(argv))


def run(args):
    if sys.platform != 'linux':
        print('Uruchom ten skrypt w Ubuntu w maszynie wirtualnej.', file=sys.stderr)
        return 1
    if args.mode == 'keys':
        try:
            return run_keyboard(args)
        except ImportError as error:
            print(f'{error}\nWykonaj source /opt/ros/jazzy/setup.bash.', file=sys.stderr)
            return 1
    try:
        from launch import LaunchService
        description = build_launch(args)
    except ImportError as error:
        print(f'{error}\nWykonaj source /opt/ros/jazzy/setup.bash i sprawdź zależności z README.md.', file=sys.stderr)
        return 1
    service = LaunchService(argv=[])
    service.include_launch_description(description)
    return service.run()


if __name__ == '__main__':
    raise SystemExit(main())
