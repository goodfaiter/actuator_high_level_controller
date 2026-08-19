import enum
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32

from .trajectory_generator import FixedGenerator, RampGenerator, RandomGenerator, SineGenerator, StepGenerator


class Mode(enum.Enum):
    MANUAL = 0
    RANDOM = 1
    STEP = 2
    RAMP = 3
    ZERO = 4
    NA = 5
    SINE = 6
    RL = 7
    FIXED = 8


class HighLevelController(Node):
    def __init__(self):
        super().__init__("actuator_high_level_controller")

        self._desired_position_rad = 0.0
        self._measured_position_rad = 0.0
        self._desired_ee_angle_rad = 0.0
        self._rl_position_delta_rad = 0.0

        self._button_wait_time: float = 1.0
        self._joy_call_time = time.time()
        self._mode: Mode = Mode.MANUAL
        self._latest_joy: Joy = None
        self._circle_last_advance_time = 0.0
        self._triangle_last_advance_time = 0.0
        self.circle_triangle_advance_period_sec = 0.02

        # Trajectory generators
        self._random_generator = RandomGenerator(0.0, 2.0 * np.pi)
        self._step_generator = StepGenerator(step_size=0.5)
        self._angle_step_generator = StepGenerator(step_size=0.1 * np.pi, ceiling=0.5 * np.pi)
        self._fixed_generator = FixedGenerator()
        self._ramp_generator = RampGenerator(min_step_size=0.02, max_step_size=0.02)
        self._sine_generator = SineGenerator(amplitude=np.pi, min_freq=0.5, max_freq=2.0, phase=1.5 * np.pi)

        self._declare_parameters()
        self._setup_publishers_subscribers()

        self.control_timer = self.create_timer(1.0 / 80.0, self._control_callback)

    def _declare_parameters(self):
        self.joystick_topic = self.declare_parameter("joystick_topic", "/joy").get_parameter_value().string_value
        self.measured_position_topic = (
            self.declare_parameter("measured_position_topic", "/measured_position_rad").get_parameter_value().string_value
        )
        self.rl_position_delta_topic = (
            self.declare_parameter("rl_position_delta_topic", "/rl_position_delta_rad").get_parameter_value().string_value
        )
        self.desired_position_topic = (
            self.declare_parameter("desired_position_topic", "/desired_position_rad").get_parameter_value().string_value
        )
        self.desired_ee_angle_topic = (
            self.declare_parameter("desired_ee_angle_topic", "/desired_ee_angle_rad").get_parameter_value().string_value
        )

    def _setup_publishers_subscribers(self):
        self.joystick_subscription = self.create_subscription(Joy, self.joystick_topic, self._joystick_callback, 10)
        self.measured_position_subscription = self.create_subscription(
            Float32, self.measured_position_topic, self._measured_position_callback, 10
        )
        self.rl_position_delta_subscription = self.create_subscription(
            Float32, self.rl_position_delta_topic, self._rl_position_delta_callback, 10
        )

        self.desired_position_publisher = self.create_publisher(Float32, self.desired_position_topic, 10)
        self.desired_ee_angle_publisher = self.create_publisher(Float32, self.desired_ee_angle_topic, 10)

    def _joystick_callback(self, msg: Joy):
        """Store latest joystick message, handle button advances and mode selection."""
        self._latest_joy = msg

        # X was pressed
        if msg.buttons[0] == 1:
            if time.time() - self._joy_call_time > self._button_wait_time:
                self._random_generator.advance()
                # Future: use fixed generator instead
                # self._fixed_generator.advance()
                # self._button_wait_time = self._fixed_generator.get_wait_time()
                self._button_wait_time = np.random.uniform(0.2, 3.0)
                self._mode = Mode.RANDOM
                self._joy_call_time = time.time()
        # Circle was pressed
        elif msg.buttons[1] == 1:
            if time.time() - self._circle_last_advance_time > self.circle_triangle_advance_period_sec:
                self._sine_generator.advance()
                self._circle_last_advance_time = time.time()
            self._mode = Mode.SINE
        # Square was pressed
        elif msg.buttons[3] == 1:
            if time.time() - self._joy_call_time > 2.0:
                self._step_generator.advance()
                self._mode = Mode.STEP
        # Triangle was pressed
        elif msg.buttons[2] == 1:
            if time.time() - self._triangle_last_advance_time > self.circle_triangle_advance_period_sec:
                self._ramp_generator.advance()
                self._triangle_last_advance_time = time.time()
            self._mode = Mode.RAMP
        # Option was pressed
        elif msg.buttons[9] == 1:
            self._mode = Mode.ZERO
        # Right joystick moved
        elif msg.axes[3] > 0.01:
            self._mode = Mode.RL
        # Left Joystick moved
        elif msg.axes[0] > 0.01 or msg.axes[0] < -0.01:
            self._mode = Mode.MANUAL

    def _measured_position_callback(self, msg: Float32):
        self._measured_position_rad = msg.data

    def _rl_position_delta_callback(self, msg: Float32):
        self._rl_position_delta_rad = msg.data

    def _publish_desired_position(self, position_rad: float):
        msg = Float32()
        msg.data = position_rad
        self.desired_position_publisher.publish(msg)

    def _publish_desired_ee_angle(self, angle_rad: float):
        msg = Float32()
        msg.data = angle_rad
        self.desired_ee_angle_publisher.publish(msg)

    def _control_callback(self):
        if self._latest_joy is None:
            return

        msg = self._latest_joy
        desired_position_rad = self._measured_position_rad

        if self._mode == Mode.RANDOM:
            desired_position_rad = self._random_generator.generate()
        elif self._mode == Mode.STEP:
            desired_position_rad = self._step_generator.generate()
        elif self._mode == Mode.RAMP:
            desired_position_rad = self._ramp_generator.generate()
        elif self._mode == Mode.FIXED:
            desired_position_rad = self._fixed_generator.generate()
        elif self._mode == Mode.SINE:
            desired_position_rad = self._sine_generator.generate()
        elif self._mode == Mode.ZERO:
            desired_position_rad = 0.0
        elif self._mode == Mode.MANUAL:
            desired_position_rad = msg.axes[0] * 2.0 * math.pi
        elif self._mode == Mode.RL:
            self._desired_ee_angle_rad = np.clip(msg.axes[3] * 0.5 * np.pi, 0.0, None)
            desired_position_rad = np.clip(
                self._measured_position_rad + self._rl_position_delta_rad, 0.0, 2.0 * np.pi
            )

        self._publish_desired_ee_angle(self._desired_ee_angle_rad)
        self._publish_desired_position(desired_position_rad)


def main(args=None):
    rclpy.init(args=args)
    controller = HighLevelController()

    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
