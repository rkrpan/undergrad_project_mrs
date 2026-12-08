"""A* + drone/winch mission: move the tethered object to the goal.

Run (simulator already started with the same yaml):

    ros2 run undergrad_project_mrs astar_mission

Idea (leapfrog):
  1. build_map + A* give a path for the OBJECT, start -> goal
  2. the path is cut into hops of at most HOP metres
  3. for every hop:
       a. winch lets out the tether so the drone can fly ahead
       b. the drone flies to the next point of the path and freezes
       c. winch pulls in until /tether/object_pose is at the drone (xy)
  4. repeat until the object is at the goal, then the drone lands

Files needed next to this one: astar.py, build_map.py. Edit the constants
below to match your scenario.
"""
import math
import time

import rclpy
import yaml
from crazyflie_interfaces.srv import GoTo, Land, Takeoff
from geometry_msgs.msg import Point, PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Float64

from astar_sim.astar import astar, heuristic, find_start_goal, resample, simplify
from astar_sim.build_map import buildMap, cell_to_world

# ---------------------------------------------------------------- settings
#YAML_FILE = '/root/ros2_ws/src/undergrad_project_mrs/scenarios/my_world.yaml'
UAV = 'cf_1'
FLY_HEIGHT = 1.0      # m
HOP = 0.8             # m, how far the drone flies ahead of the object per step
UAV_SPEED = 0.4       # m/s
WINCH_RATE = 0.5      # m/s (sim caps it at max_reel_speed)
ARRIVE_TOL = 0.15     # m, object counts as "at the drone" within this distance
PULL_TIMEOUT = 25.0   # s, give up pulling after this long
SLACK = 0.2           # m, extra tether paid out so the drone never pulls the object


class AstarMission(Node):

    def __init__(self):
        super().__init__('astar_mission')
        self.uav_takeoff_client = self.create_client(Takeoff, f'/{UAV}/takeoff')
        self.uav_go_to_client = self.create_client(GoTo, f'/{UAV}/go_to')
        self.uav_land_client = self.create_client(Land, f'/{UAV}/land')
        self.winch_pub = self.create_publisher(Float64, '/winch/cmd_rate', 10)
        self.object_xy = None
        self.create_subscription(PoseStamped, '/tether/object_pose', self.on_object_pose, 10)

        self.declare_parameter("world_yaml", '/root/ros2_ws/src/undergrad_project_mrs/scenarios/my_world.yaml')
        self.declare_parameter("path_yaml", '/root/ros2_ws/src/undergrad_project_mrs/astar_sim/path.yaml')

    # ------------------------------------------------------------ planning
    # ne treba
    def plan(self):
        """Return the object's path as world (x, y) points, split into hops."""
        world_yaml = self.get_parameter("world_yaml").get_parameter_value().string_value
        grid, corner, res = buildMap(yamlFileName=world_yaml)
        start, goal = find_start_goal(grid)
        cells = astar(start, goal, grid, heuristic)
        corners = simplify(cells)
        world = [cell_to_world(c, corner, res) for c in corners]
        self.get_logger().info(f'A*: {len(cells)} cells -> {len(world)} corners')
        return resample(world, HOP)
    # ------------------------------------------------------------ mission

    def load_path(self):
        path_yaml = self.get_parameter("path_yaml").get_parameter_value().string_value

        with open(path_yaml, "r") as yaml_file:
            path = yaml.safe_load(yaml_file)
        return path

    # ------------------------------------------------------------ mission
    def run(self):
        while self.object_xy is None and rclpy.ok():
            self.get_logger().info('waiting for /tether/object_pose ...', throttle_duration_sec=2.0)
            self.wait(0.2)

        #path = self.plan()
        path = self.load_path()
        self.get_logger().info(f'{len(path) - 1} hops to the goal')

        self.uav_takeoff(FLY_HEIGHT, duration=3.0)
        drone_xy = self.object_xy  # NOTE: assumes the drone starts above the object;
        # if not, read the drone start pose from the yaml / its pose topic instead.

        for k, (tx, ty) in enumerate(path[1:], start=1):
            hop_len = math.hypot(tx - drone_xy[0], ty - drone_xy[1])

            # a) pay out tether so the drone can fly ahead without dragging the object
            self.winch(+WINCH_RATE, seconds=(hop_len + SLACK) / WINCH_RATE)

            # b) drone flies to the next point and freezes there
            self.uav_go_to(tx, ty, FLY_HEIGHT, yaw=0.0, duration=max(hop_len / UAV_SPEED, 1.0))
            drone_xy = (tx, ty)

            # c) winch pulls the object up to the drone
            ok = self.pull_until_at(tx, ty)
            self.get_logger().info(
                f'hop {k}/{len(path) - 1}: object at '
                f'({self.object_xy[0]:.2f}, {self.object_xy[1]:.2f}), target ({tx:.2f}, {ty:.2f})'
                + ('' if ok else '  [TIMEOUT]'))
            if not ok:
                self.get_logger().error('object did not reach the drone, stopping')
                break

        self.uav_land(duration=3.0)
        self.get_logger().info('done')

    def pull_until_at(self, tx, ty):
        """Reel in until the object is within ARRIVE_TOL of (tx, ty)."""
        self.winch_pub.publish(Float64(data=-WINCH_RATE))
        end = time.monotonic() + PULL_TIMEOUT
        ok = False
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if math.hypot(self.object_xy[0] - tx, self.object_xy[1] - ty) < ARRIVE_TOL:
                ok = True
                break
        self.winch_pub.publish(Float64(data=0.0))
        self.wait(0.3)
        return ok

    # ------------------------------------------------------------ UAV
    def uav_takeoff(self, height, duration):
        request = Takeoff.Request()
        request.height = float(height)
        request.duration = Duration(seconds=duration).to_msg()
        self.call(self.uav_takeoff_client, request)
        self.wait(duration)

    def uav_go_to(self, x, y, z, yaw, duration, relative=False):
        request = GoTo.Request()
        request.relative = relative
        request.goal = Point(x=float(x), y=float(y), z=float(z))
        request.yaw = float(yaw)
        request.duration = Duration(seconds=duration).to_msg()
        self.call(self.uav_go_to_client, request)
        self.wait(duration)

    def uav_land(self, duration):
        request = Land.Request()
        request.height = 0.0
        request.duration = Duration(seconds=duration).to_msg()
        self.call(self.uav_land_client, request)
        self.wait(duration)

    # ------------------------------------------------------------ winch
    def winch(self, rate, seconds):
        """Open-loop winch: rate m/s (<0 in, >0 out) for `seconds`, then stop."""
        while self.winch_pub.get_subscription_count() == 0:
            self.get_logger().info('waiting for /winch/cmd_rate ...', throttle_duration_sec=2.0)
            self.wait(0.1)
        self.winch_pub.publish(Float64(data=float(rate)))
        self.wait(seconds)
        self.winch_pub.publish(Float64(data=0.0))

    # ------------------------------------------------------------ helpers
    def on_object_pose(self, msg):
        self.object_xy = (msg.pose.position.x, msg.pose.position.y)

    def call(self, client, request):
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f'waiting for {client.srv_name} ...')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main(args=None):
    rclpy.init(args=args)
    node = AstarMission()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.winch_pub.publish(Float64(data=0.0))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()