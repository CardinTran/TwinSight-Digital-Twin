import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from .base_guard import BaseCommandGuard
from ros_robot_controller_msgs.msg import MotorSpeedControl, MotorsSpeedControl  

class MecanumChassis(Node):
    def __init__(self, wheelbase=0.1368, track_width=0.1410, wheel_diameter=0.065, max_linear_speed=1.0,
                 max_angular_speed=1.0, supervised=False, duty_limit_pct=100):
        super().__init__('mecanum_chassis')

        # 麦克纳姆轮的物理参数
        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_diameter = wheel_diameter
        self.max_linear_speed = max_linear_speed  # 最大线性速度 (m/s)
        self.max_angular_speed = max_angular_speed  # 最大角速度 (rad/s)

        self.guard = BaseCommandGuard(
            timeout=float(self.declare_parameter('command_timeout_sec', 0.5).value),
            maximum=(float(self.declare_parameter('max_forward_m_s', 0.3).value),
                     float(self.declare_parameter('max_lateral_m_s', 0.2).value),
                     float(self.declare_parameter('max_yaw_rad_s', 1.0).value)),
            acceleration=(float(self.declare_parameter('linear_acceleration_m_s2', 0.5).value),) * 2 +
                         (float(self.declare_parameter('yaw_acceleration_rad_s2', 1.0).value),))
        if supervised:
            # The mobile demo feeds this same guard and mixer in-process. Public velocity/enable
            # topics and the legacy motor output are intentionally not created in this mode.
            self.guard = BaseCommandGuard(maximum=(max_linear_speed * duty_limit_pct / 100, .01, .01),
                                          acceleration=(.25, .25, .5))
            return
        self.create_subscription(TwistStamped, '/base/cmd_vel_stamped', self.stamped_command, 1)
        # Compatibility is an explicit commissioning choice, never a parallel default bypass.
        if self.declare_parameter('accept_legacy_cmd_vel', False).value:
            self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 1)
            self.get_logger().warning('Legacy /cmd_vel enabled: source timestamps are unavailable. Enable and watchdog still apply.')
        self.create_service(SetBool, '/base/enable', self.enable_callback)
        self.create_service(Trigger, '/base/stop', self.stop_callback)
        self.status_publisher = self.create_publisher(String, '/base/status', 1)
        self.last_tick = time.monotonic()
        self.create_timer(1.0 / 30.0, self.control_tick)

        self.publisher = self.create_publisher(MotorsSpeedControl, '/ros_robot_controller/set_motor_speeds', 10)

    def speed_convert(self, speed, max_speed):
        """
        将速度从 m/s 转换为电机速度，并映射到 -100 到 100 范围。
        :param speed: 速度（m/s）
        :param max_speed: 最大速度（m/s）
        :return: 电机控制速度 (-100 到 100)
        """
        # 按比例将速度转换为电机控制速度
        motor_speed = (speed / max_speed) * 100
        motor_speed = max(-100, min(100, motor_speed))  # 限制在 -100 到 100 之间
        return motor_speed
    # def speed_convert(self, speed, max_speed, angular_speed_factor=10.0):
    #     """
    #     将速度从 m/s 转换为电机速度，并映射到 -100 到 100 范围。
    #     :param speed: 速度（m/s）或角速度（rad/s）
    #     :param max_speed: 最大速度（m/s）或角速度
    #     :param angular_speed_factor: 角速度的比例因子，控制角速度的映射范围
    #     :return: 电机控制速度 (-100 到 100)
    #     """
    #     # 对角速度的映射进行调整
    #     if speed == 0:
    #         motor_speed = 0
    #     else:
    #         if abs(speed) <= max_speed:
    #             motor_speed = (speed / max_speed) * 100
    #         else:
    #             motor_speed = angular_speed_factor * speed
    #             motor_speed = max(-100, min(100, motor_speed))  # 限制在 -100 到 100 之间
        
    #     return motor_speed


    def cmd_vel_callback(self, msg: Twist):
        """
        订阅/cmd_vel话题，获取线性速度和角速度，计算并发布四个电机的速度。
        :param msg: 订阅的Twist消息
        """
        self.accept_command(msg, time.time())

    def stamped_command(self, message):
        if not self.guard.enabled:
            return  # Preserve the first fault reason while queued packets drain.
        if message.header.frame_id not in ('', 'base_link'):
            self.guard.stop('stopped invalid-frame')
            self.get_logger().warning(f'Rejected wheel command: unexpected frame {message.header.frame_id!r}')
            return
        if not 0 <= message.header.stamp.nanosec < 1_000_000_000:
            self.guard.stop('stopped invalid-command')
            self.get_logger().warning(f'Rejected wheel command: invalid nanosec {message.header.stamp.nanosec}')
            return
        self.accept_command(message.twist, message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)

    def accept_command(self, message, stamp):
        if not self.guard.enabled:
            return
        values = (message.linear.x, message.linear.y, message.angular.z)
        wall_now = time.time()
        try:
            # Only planar FLU components are permitted.
            if any(value != 0 for value in (message.linear.z, message.angular.x, message.angular.y)):
                raise ValueError('non-planar base command')
            self.guard.command(values, time.monotonic(), wall_now, stamp)
        except (ValueError, TypeError) as exception:
            self.guard.stop('stopped invalid-command')
            self.get_logger().warning(
                f'Rejected wheel command: {exception}; vx/vy/wz={values!r}; stamp={stamp:.9f}; Pi UTC={wall_now:.9f}'
            )

    def enable_callback(self, request, response):
        self.guard.enable(request.data, time.monotonic(), time.time())
        response.success = True
        response.message = 'Base enabled' if request.data else 'Base disabled'
        return response

    def stop_callback(self, request, response):
        self.guard.stop()
        self.publisher.publish(self.set_velocity(0, 0, 0))
        response.success = True
        response.message = 'Base stopped; explicit enable required'
        return response

    def control_tick(self):
        now = time.monotonic()
        velocity = self.guard.tick(now, now - self.last_tick)
        self.last_tick = now
        self.publisher.publish(self.set_velocity(*velocity))
        self.status_publisher.publish(String(data='base real ' + self.guard.status))

    def set_velocity(self, linear_x, linear_y, angular_z):
        """
        根据线性速度和角速度计算每个电机的控制速度
        :param linear_x: x方向线性速度（m/s）
        :param linear_y: y方向线性速度（m/s）
        :param angular_z: 角速度（rad/s）
        :return: MotorsSpeedControl 消息，包含四个电机的速度信息
        """
        # 计算四个电机的速度
        motor1 = (linear_x - linear_y - angular_z * (self.wheelbase + self.track_width) / 2)
        motor2 = (linear_x + linear_y - angular_z * (self.wheelbase + self.track_width) / 2)
        motor3 = (linear_x + linear_y + angular_z * (self.wheelbase + self.track_width) / 2)
        motor4 = (linear_x - linear_y + angular_z * (self.wheelbase + self.track_width) / 2)

        # 映射电机速度到 -100 到 100 范围
        motor_speeds = [self.speed_convert(v, self.max_linear_speed) for v in [-motor1, motor3, -motor2, motor4]]

        msg = MotorsSpeedControl()
        msg.data = []
        for i in range(4):
            motor_msg = MotorSpeedControl()
            motor_msg.id = i + 1  # 电机编号
            motor_msg.speed = float(motor_speeds[i])  # 电机速度
            msg.data.append(motor_msg)

        return msg
    # def set_velocity(self, linear_x, linear_y, angular_z):
    #     """
    #     根据线性速度和角速度计算每个电机的控制速度
    #     :param linear_x: x方向线性速度（m/s）
    #     :param linear_y: y方向线性速度（m/s）
    #     :param angular_z: 角速度（rad/s）
    #     :return: MotorsSpeedControl 消息，包含四个电机的速度信息
    #     """
    #     motor1 = (linear_x - linear_y - angular_z * (self.wheelbase + self.track_width) / 2)
    #     motor2 = (linear_x + linear_y - angular_z * (self.wheelbase + self.track_width) / 2)
    #     motor3 = (linear_x + linear_y + angular_z * (self.wheelbase + self.track_width) / 2)
    #     motor4 = (linear_x - linear_y + angular_z * (self.wheelbase + self.track_width) / 2)

    #     # 使用调整过的speed_convert
    #     motor_speeds = [self.speed_convert(v, self.max_linear_speed, angular_speed_factor=10.0) for v in [-motor1, motor2, -motor3, motor4]]

    #     msg = MotorsSpeedControl()
    #     msg.data = []

    #     for i in range(4):
    #         motor_msg = MotorSpeedControl()
    #         motor_msg.id = i + 1  # 电机编号
    #         motor_msg.speed = float(motor_speeds[i])  # 电机速度
    #         msg.data.append(motor_msg)

    #     return msg

def main(args=None):
    # 初始化rclpy库
    rclpy.init(args=args)

    # 创建MecanumChassis节点
    mecanum_chassis = MecanumChassis()

    try:
        rclpy.spin(mecanum_chassis)
    except KeyboardInterrupt:
        pass
    finally:
        mecanum_chassis.guard.stop('stopped shutdown')
        mecanum_chassis.publisher.publish(mecanum_chassis.set_velocity(0, 0, 0))
        mecanum_chassis.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
