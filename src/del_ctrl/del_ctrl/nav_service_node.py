import math
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import String  # NEW
from del_inter.srv import GoTo


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class NavServiceNode(Node):
    def __init__(self):
        super().__init__('nav_service_node')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('zone_L', [0.0, 0.0])
        self.declare_parameter('zone_A', [2.5, 2.0])
        self.declare_parameter('zone_B', [2.5, -2.0])
        self.declare_parameter('zone_C', [-2.5, 2.0])
        self.declare_parameter('zone_D', [-2.5, -2.0])
        self.declare_parameter('linear_speed', 0.35)
        self.declare_parameter('angular_speed', 0.7)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('obstacle_stop_dist', 0.35)

        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0
        self.uv_left_dist = float('inf')
        self.uv_right_dist = float('inf')
        self.current_zone = 'L'  # NEW: Robot starts on Loading pad L

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.zone_pub = self.create_publisher(String, '/current_zone', 10)  # NEW
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Range, '/uv_left', self.uv_left_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Range, '/uv_right', self.uv_right_cb, 10, callback_group=self.cb_group)
        self.srv = self.create_service(GoTo, '/go_to', self.handle_go_to, callback_group=self.cb_group)

        # NEW: Broadcast current zone every 0.5s so cargo_action_node & GUI stay in sync
        self.create_timer(0.5, self.publish_zone)
        self.get_logger().info('NavServiceNode ready on /go_to')

    def publish_zone(self):
        msg = String()
        msg.data = self.current_zone
        self.zone_pub.publish(msg)

    def odom_callback(self, msg):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.curr_yaw = math.atan2(siny_cosp, cosy_cosp)

    def uv_left_cb(self, msg):
        self.uv_left_dist = msg.range

    def uv_right_cb(self, msg):
        self.uv_right_dist = msg.range

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def handle_go_to(self, request, response):
        zone = request.target.strip().upper()
        param_name = f'zone_{zone}'

        if not self.has_parameter(param_name):
            response.success = False
            response.message = f'Unknown zone "{zone}". Use L, A, B, C, or D.'
            return response

        target_x, target_y = self.get_parameter(param_name).value
        lin_spd = self.get_parameter('linear_speed').value
        ang_spd = self.get_parameter('angular_speed').value
        tol = self.get_parameter('goal_tolerance').value
        stop_dist = self.get_parameter('obstacle_stop_dist').value

        dist = math.hypot(target_x - self.curr_x, target_y - self.curr_y)

        # NEW: Prevent wandering if already parked at the requested zone
        if self.current_zone == zone and dist < 0.35:
            self.stop_robot()
            response.success = True
            response.message = f'Already parked at Zone {zone}!'
            self.get_logger().info(response.message)
            return response

        self.current_zone = 'MOVING'  # NEW: Lock loading/unloading while driving
        self.publish_zone()
        self.get_logger().info(f'Driving to Zone {zone} at ({target_x}, {target_y})...')

        while rclpy.ok():
            dx = target_x - self.curr_x
            dy = target_y - self.curr_y
            dist = math.hypot(dx, dy)

            if dist < tol:
                break

            if min(self.uv_left_dist, self.uv_right_dist) < stop_dist:
                self.stop_robot()
                time.sleep(0.2)
                continue

            desired_yaw = math.atan2(dy, dx)
            yaw_err = normalize_angle(desired_yaw - self.curr_yaw)

            cmd = Twist()
            if abs(yaw_err) > 0.25:
                cmd.linear.x = 0.0
                cmd.angular.z = ang_spd if yaw_err > 0 else -ang_spd
            else:
                cmd.linear.x = min(lin_spd, 0.8 * dist)
                cmd.angular.z = 1.5 * yaw_err

            self.cmd_pub.publish(cmd)
            time.sleep(0.05)

        self.stop_robot()
        self.current_zone = zone  # NEW: Update active zone on arrival
        self.publish_zone()
        response.success = True
        response.message = f'Reached Zone {zone} at ({self.curr_x:.2f}, {self.curr_y:.2f})'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavServiceNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
