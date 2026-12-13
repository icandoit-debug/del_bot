import logging
import random
import time

from del_inter.action import CargoTransfer
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import Pose, WrenchStamped
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
import os 


def make_cargo_sdf(weight_kg: float) -> str:
    """Builds a 0.2m x 0.2m x 0.2m SDF box with real inertia for the given mass."""
    inertia = round((1.0 / 6.0) * weight_kg * (0.2 ** 2), 4)
    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="cargo_box">
    <link name="link">
      <inertial>
        <mass>{weight_kg}</mass>
        <inertia>
          <ixx>{inertia}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{inertia}</iyy><iyz>0</iyz><izz>{inertia}</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>0.2 0.2 0.2</size></box></geometry>
        <surface>
          <friction>
            <ode>
              <mu>100.0</mu>
              <mu2>100.0</mu2>
            </ode>
          </friction>
          <contact>
            <ode>
              <kp>10000.0</kp>
              <kd>100.0</kd>
            </ode>
          </contact>
        </surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>0.2 0.2 0.2</size></box></geometry>
        <material><ambient>0.9 0.4 0.1 1</ambient></material>
      </visual>
    </link>
  </model>
</sdf>"""


class CargoActionNode(Node):
    def __init__(self):
        super().__init__('cargo_action_node')
        self.cb_group = ReentrantCallbackGroup()

        # 1. Parameters
        self.declare_parameter('max_load_weight', 100.0)
        self.declare_parameter('min_random_weight', 20.0)
        self.declare_parameter('max_random_weight', 140.0)
        default_log = os.path.join(os.path.expanduser('~'), 'del_bot_mission.log')
	`self.declare_parameter('log_file_path', default_log)

        log_path = self.get_parameter('log_file_path').value
        logging.basicConfig(
            filename=log_path,
            level=logging.INFO,
            format='%(asctime)s [%(levelname)s] %(message)s',
        )

        # 2. State variables
        self.current_zone = 'L'
        self.cargo_present = False
        self.live_loadcell_kg = 0.0

        # 3. Subscribers (Zone & Loadcell)
        self.create_subscription(
            String, '/current_zone', self.zone_cb, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            WrenchStamped,
            '/loadcell/wrench',
            self.wrench_callback,
            10,
            callback_group=self.cb_group,
        )

        # 4. Gazebo Spawn & Delete Service Clients
        self.spawn_cli = self.create_client(
            SpawnEntity, '/spawn_entity', callback_group=self.cb_group
        )
        self.delete_cli = self.create_client(
            DeleteEntity, '/delete_entity', callback_group=self.cb_group
        )

        # 5. Cargo Action Server
        self._action_server = ActionServer(
            self,
            CargoTransfer,
            '/cargo_transfer',
            self.execute_callback,
            callback_group=self.cb_group,
        )
        self.get_logger().info(
            'CargoActionNode (with Gazebo physics spawning) ready on /cargo_transfer!'
        )

    def zone_cb(self, msg):
        self.current_zone = msg.data

    def wrench_callback(self, msg):
        """Converts downward Z-force (Newtons) on loadcell_joint into kg."""
        force_z = abs(msg.wrench.force.z)
        # Subtract ~0.2 kg empty tray mass
        self.live_loadcell_kg = round(max(0.0, (force_z / 9.81) - 0.2), 2)

    def spawn_box_on_robot(self, weight_kg: float) -> bool:
        if not self.spawn_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/spawn_entity service not available in Gazebo!')
            return False

        req = SpawnEntity.Request()
        req.name = 'cargo_box'
        req.xml = make_cargo_sdf(weight_kg)
        req.reference_frame = 'del_bot::loadcell_link'
        pose = Pose()
        pose.position.z = 0.11  # Flush on top of tray (0.01 half-tray + 0.10 half-box)
        req.initial_pose = pose

        future = self.spawn_cli.call_async(req)
        while not future.done() and rclpy.ok():
            time.sleep(0.05)
        return future.result() is not None and future.result().success

    def delete_box_from_robot(self) -> bool:
        if not self.delete_cli.wait_for_service(timeout_sec=2.0):
            return False
        req = DeleteEntity.Request()
        req.name = 'cargo_box'
        future = self.delete_cli.call_async(req)
        while not future.done() and rclpy.ok():
            time.sleep(0.05)
        return future.result() is not None and future.result().success

    def execute_callback(self, goal_handle):
        op = goal_handle.request.operation.strip().upper()
        req_weight = goal_handle.request.weight
        max_w = self.get_parameter('max_load_weight').value
        min_rand = self.get_parameter('min_random_weight').value
        max_rand = self.get_parameter('max_random_weight').value

        result = CargoTransfer.Result()
        feedback = CargoTransfer.Feedback()

        if op == 'LOAD':
            if self.current_zone != 'L':
                msg = (
                    f'ABORTED: Loading only allowed at Zone L '
                    f'(currently at {self.current_zone}).'
                )
                self.get_logger().warn(msg)
                goal_handle.abort()
                result.completed = False
                result.status_message = msg
                return result

            if self.cargo_present:
                msg = (
                    f'ABORTED: Cargo already on tray ({self.live_loadcell_kg} kg). '
                    f'Unload first!'
                )
                goal_handle.abort()
                result.completed = False
                result.status_message = msg
                return result

            weight = (
                round(random.uniform(min_rand, max_rand), 1)
                if req_weight <= 0.0
                else req_weight
            )
            self.get_logger().info(f'Spawning {weight} kg box onto loadcell_link...')

            if not self.spawn_box_on_robot(weight):
                msg = 'ABORTED: Failed to spawn cargo_box in Gazebo.'
                goal_handle.abort()
                result.completed = False
                result.status_message = msg
                return result

            # Wait 0.4s so the box lands on loadcell_link and /loadcell/wrench updates
            time.sleep(0.4)
            measured_kg = self.live_loadcell_kg
            self.get_logger().info(
                f'Loadcell measured: {measured_kg} kg (Spawned: {weight} kg)'
            )

            # Check real loadcell reading (fallback to spawned weight if physics jittered)
            effective_weight = measured_kg if measured_kg > 1.0 else weight
            if effective_weight > max_w:
                self.delete_box_from_robot()
                msg = (
                    f'CANCELED: Loadcell measured {effective_weight} kg '
                    f'(> {max_w} kg limit). Box removed!'
                )
                self.get_logger().error(msg)
                logging.warning(msg)
                goal_handle.canceled()
                result.completed = False
                result.status_message = msg
                return result

            # Publish progress feedback
            for step in range(1, 6):
                time.sleep(0.3)
                feedback.progress_percentage = float(step * 20)
                feedback.current_weight = self.live_loadcell_kg
                goal_handle.publish_feedback(feedback)

            self.cargo_present = True
            msg = f'SUCCESS: Loaded box. Real loadcell reading: {self.live_loadcell_kg} kg.'
            self.get_logger().info(msg)
            logging.info(msg)
            goal_handle.succeed()
            result.completed = True
            result.status_message = msg
            return result

        elif op == 'UNLOAD':
            if self.current_zone not in ['A', 'B', 'C', 'D']:
                msg = (
                    f'ABORTED: Unloading only allowed at Zones A, B, C, or D '
                    f'(currently at {self.current_zone}).'
                )
                self.get_logger().warn(msg)
                goal_handle.abort()
                result.completed = False
                result.status_message = msg
                return result

            if not self.cargo_present:
                msg = 'ABORTED: No cargo box on tray to unload.'
                goal_handle.abort()
                result.completed = False
                result.status_message = msg
                return result

            for step in range(1, 5):
                time.sleep(0.3)
                feedback.progress_percentage = float(step * 20)
                feedback.current_weight = self.live_loadcell_kg
                goal_handle.publish_feedback(feedback)

            self.delete_box_from_robot()
            time.sleep(0.3)
            feedback.progress_percentage = 100.0
            feedback.current_weight = self.live_loadcell_kg
            goal_handle.publish_feedback(feedback)

            self.cargo_present = False
            msg = (
                f'SUCCESS: Unloaded cargo box. '
                f'Loadcell now reads {self.live_loadcell_kg} kg.'
            )
            self.get_logger().info(msg)
            logging.info(msg)
            goal_handle.succeed()
            result.completed = True
            result.status_message = msg
            return result

        else:
            goal_handle.abort()
            result.completed = False
            result.status_message = f'ABORTED: Unknown operation "{op}".'
            return result


def main(args=None):
    rclpy.init(args=args)
    node = CargoActionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
