"""Move the tethered object to the goal with the UGV, the UAV and the winch working together.

    ros2 run undergrad_project_mrs astar_tether_mission

The rope runs  winch -> UGV -> UAV -> object.  For every hop of the object path:
  1. the UGV drives to the spot chosen by tether_planner.choose_guide()
  2. the UAV flies ahead to the hop target and hovers there
  3. the winch reels in until the object arrives under the UAV
Before every move the winch pays out as much rope as the move needs (plus SLACK), and the
planner has already checked that all three rope segments stay clear of the obstacles.

Start the simulator first (restart it before every run, so everybody starts at the yaml positions).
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

from astar_sim.build_map import buildMap
from undergrad_project_mrs.tether_planner import PlanError, World, plan_mission, rope_length, rope_violations

from geometry_msgs.msg import Twist

# ---------------------------------------------------------------- settings
#YAML_FILE = '/root/ros2_ws/src/undergrad_project_mrs/scenarios/my_world.yaml'
UGV = 'herover_1'
UAV = 'cf_1'
FLY_HEIGHT = 0.5      # m
HOP = 1.0             # m, longest object move per hop
UAV_SPEED = 0.4       # m/s
UGV_SPEED = 0.25      # m/s
WINCH_RATE = 0.5      # m/s (the sim caps it at max_reel_speed)
ARRIVE_TOL = 0.15     # m, object counts as "at the UAV" within this distance
PULL_TIMEOUT = 30.0   # s
SLACK = 0.1           # m, extra rope paid out before a move so nothing is dragged


class TetherMission(Node):

    def __init__(self):
        super().__init__('astar_tether_mission')
        #self.ugv_go_to_client = self.create_client(GoTo, f'/{UGV}/go_to')
        self.uav_takeoff_client = self.create_client(Takeoff, f'/{UAV}/takeoff')
        self.uav_go_to_client = self.create_client(GoTo, f'/{UAV}/go_to')
        self.uav_land_client = self.create_client(Land, f'/{UAV}/land')
        self.winch_pub = self.create_publisher(Float64, '/winch/cmd_rate', 10)
        self.object_xy = None
        self.rope_len = 0.0       # our estimate of the rope length that has been paid out
        self.create_subscription(PoseStamped, '/tether/object_pose', self.on_object_pose, 10)

        ## novo
        self.declare_parameter("world_yaml", '/root/ros2_ws/src/undergrad_project_mrs/scenarios/my_world.yaml')
        self.declare_parameter("path_yaml", '/root/ros2_ws/src/undergrad_project_mrs/astar_sim/path.yaml')
        self.ugv_pub = self.create_publisher(Twist, f'/{UGV}/cmd_vel', 10)


    # ------------------------------------------------------------ scene
    def load_scene(self):
        world_yaml = self.get_parameter("world_yaml").get_parameter_value().string_value

        grid, corner, res = buildMap(yamlFileName=world_yaml)
        res = res[0] ## novo
        with open(world_yaml) as f:
            cfg = yaml.safe_load(f)
        t = cfg['tether']
        W = (float(t['winch']['x']), float(t['winch']['y']))
        goal = (float(t['goal']['x']), float(t['goal']['y']))
        g = cfg['ground_robots'][0]['pose']      # first ground robot = the UGV
        u = cfg['crazyflies'][0]['pose']         # first crazyflie = the UAV
        G = (float(g['x']), float(g['y']))
        U = (float(u['x']), float(u['y']))
        O = self.object_xy                       # live object position
        return World(grid, corner, res), W, G, U, O, goal


    # ------------------------------------------------------------ mission
    def run(self):
        path_yaml = self.get_parameter("path_yaml").get_parameter_value().string_value

        while self.object_xy is None and rclpy.ok():
            self.get_logger().info('waiting for /tether/object_pose ...', throttle_duration_sec=2.0)
            self.wait(0.2)

        world, W, G, U, O, goal = self.load_scene()
        bad = rope_violations(world, W, G, U, O)
        if bad:
            self.get_logger().warn(f'the rope already touches an obstacle at the start: {bad}')

        try:
            path, steps = plan_mission(world, W, G, U, O, path_yaml)
        except PlanError as e:
            self.get_logger().error(f'PLANNING FAILED: {e}')
            return
        self.get_logger().info(f'plan ok: {len(steps)} hops. winch=({W[0]:.2f},{W[1]:.2f}) '
                               f'UGV=({G[0]:.2f},{G[1]:.2f}) UAV=({U[0]:.2f},{U[1]:.2f}) '
                               f'object=({O[0]:.2f},{O[1]:.2f}) goal=({goal[0]:.2f},{goal[1]:.2f})')

        # the rope is taut at the start (we assume), the UAV needs extra for its climb
        self.rope_len = rope_length(W, G, U, O, 0.0)
        self.ensure_rope(rope_length(W, G, U, O, FLY_HEIGHT) + SLACK)
        self.uav_takeoff(FLY_HEIGHT, duration=3.0)

        for k, st in enumerate(steps, start=1):
            T, Gn = st['T'], st['G']
            self.get_logger().info(
                f'hop {k}/{len(steps)}: UGV -> ({Gn[0]:.2f},{Gn[1]:.2f}), '
                f'UAV and object -> ({T[0]:.2f},{T[1]:.2f})')

            # 1) UGV to its new spot
            self.ensure_rope(rope_length(W, Gn, U, O, FLY_HEIGHT) + SLACK)
            self.ugv_move(G, Gn)
            G = Gn

            # 2) UAV ahead to the hop target
            self.ensure_rope(rope_length(W, G, T, O, FLY_HEIGHT) + SLACK)
            self.uav_move(U, T)
            U = T

            # 3) winch pulls the object under the UAV
            if not self.pull_until_at(T[0], T[1]):
                self.get_logger().error(
                    f'object did not reach ({T[0]:.2f},{T[1]:.2f}), stopping '
                    f'(object at {self.object_xy[0]:.2f},{self.object_xy[1]:.2f})')
                break
            O = T
            self.rope_len = rope_length(W, G, U, O, FLY_HEIGHT)   # taut again

        self.uav_land(duration=3.0)
        self.get_logger().info('done')

    # ------------------------------------------------------------ rope / winch
    def ensure_rope(self, needed):
        """Pay out rope until at least `needed` metres are out (never reels in)."""
        if needed > self.rope_len:
            self.winch(+WINCH_RATE, seconds=(needed - self.rope_len) / WINCH_RATE)
            self.rope_len = needed

    def winch(self, rate, seconds):
        return
        while self.winch_pub.get_subscription_count() == 0:
            self.get_logger().info('waiting for /winch/cmd_rate ...', throttle_duration_sec=2.0)
            self.wait(0.1)
        self.winch_pub.publish(Float64(data=float(rate)))
        self.wait(seconds)
        self.winch_pub.publish(Float64(data=0.0))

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

    # ------------------------------------------------------------ robots
    def ugv_move(self, a, b):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d < 0.03:
            return
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        self.ugv_go_to(b[0], b[1], yaw, duration=max(d / UGV_SPEED, 1.0), relative=False)

    def uav_move(self, a, b):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d < 0.03:
            return
        self.uav_go_to(b[0], b[1], FLY_HEIGHT, 0.0, duration=max(d / UAV_SPEED, 1.0), relative=False)

    def ugv_go_to(self, x, y, yaw, duration, relative=True):
        # request = GoTo.Request()
        # request.relative = relative
        # request.goal = Point(x=float(x), y=float(y))
        # request.yaw = float(yaw)
        # request.duration = Duration(seconds=duration).to_msg()        
        msg = Twist()
        msg.linear.x = float(x)
        msg.linear.y = float(y)
        msg.angular.z = float(yaw)
        self.ugv_pub.publish(msg)
        #self.call(self.ugv_go_to_client, request)        
        self.wait(duration)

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
    node = TetherMission()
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
