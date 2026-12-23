#!/usr/bin/env python3
"""Translate measured GHOST lift rotation into a rough URDF carriage height."""

import math

import rclpy
from ghost_msgs.msg import V5SensorUpdate
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


LIFT_MAX_HEIGHT_M = 0.60  # Matches lift_slide's upper limit in baby_jerry.urdf.


def lift_height_m(position_deg, zero_deg, meters_per_degree):
    """Return bounded visual travel; invalid telemetry must not create a TF."""
    if not all(math.isfinite(x) for x in (position_deg, zero_deg, meters_per_degree)):
        raise ValueError("Lift position, zero, and scale must be finite")
    if meters_per_degree <= 0:
        raise ValueError("meters_per_degree must be positive")
    return min(LIFT_MAX_HEIGHT_M, max(0.0, (position_deg - zero_deg) * meters_per_degree))


class LiftJointStatePublisher(Node):
    def __init__(self):
        super().__init__("lift_joint_state_publisher")
        defaults = {
            "sensor_topic": "/v5/sensor_update",
            "joint_state_topic": "/visualization/joint_states",
            "motor_name": "lift1_motor",
            "motor_zero_deg": 132.0,
            "meters_per_degree": 0.0003,
            "zero_on_first_message": False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        value = lambda name: self.get_parameter(name).value
        self.motor_name = value("motor_name")
        self.zero_deg = float(value("motor_zero_deg"))
        self.scale = float(value("meters_per_degree"))
        lift_height_m(self.zero_deg, self.zero_deg, self.scale)
        self.needs_zero = value("zero_on_first_message")
        self.warned_missing = False
        self.publisher = self.create_publisher(JointState, value("joint_state_topic"), 10)
        self.subscription = self.create_subscription(
            V5SensorUpdate, value("sensor_topic"), self.on_sensor_update,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f"Lift visual: {self.motor_name}, zero={self.zero_deg} deg, "
            f"scale={self.scale} m/deg, zero_on_first_message={self.needs_zero}"
        )

    def on_sensor_update(self, message):
        motor = next((m for m in message.motors
                      if m.device_header.name == self.motor_name), None)
        if motor is None:
            if not self.warned_missing:
                self.get_logger().warning(f"No {self.motor_name} in sensor update; waiting")
                self.warned_missing = True
            return
        position = float(motor.curr_position)
        if not math.isfinite(position):
            return
        if self.needs_zero:
            self.zero_deg = position
            self.needs_zero = False
            self.get_logger().info(f"Captured lift zero: {self.zero_deg} deg")
        joints = JointState()
        joints.header.stamp = message.header.stamp
        if joints.header.stamp.sec == 0 and joints.header.stamp.nanosec == 0:
            joints.header.stamp = self.get_clock().now().to_msg()
        # Keep the existing model's wheel visuals present; wheel feedback is separate work.
        joints.name = ["revolute_1", "revolute_2", "revolute_3", "lift_slide"]
        joints.position = [0.0, 0.0, 0.0, lift_height_m(position, self.zero_deg, self.scale)]
        self.publisher.publish(joints)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LiftJointStatePublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
