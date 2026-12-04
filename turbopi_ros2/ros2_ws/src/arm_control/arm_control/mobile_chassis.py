"""Physical demo bridge to the existing guarded mecanum mixer and STM32 receiver."""
import time

from std_msgs.msg import String
from controller.mecanum import MecanumChassis
from ros_robot_controller.wheel_interlock import WheelLink, MOBILE_WHEELS, MOBILE_ACK


class MobileChassis:
    def __init__(self, node, gate, key):
        self.gate = gate
        self.link = WheelLink(key)
        self.mixer = MecanumChassis(max_linear_speed=.55, supervised=True)
        self.guard = self.mixer.guard
        self.publisher = node.create_publisher(String, MOBILE_WHEELS, 1)
        self.subscription = node.create_subscription(String, MOBILE_ACK, self._ack, 1)
        self.ack_at = float('-inf')
        self.zero = False
        self.gate.reserve_mobile(True)

    def _ack(self, packet):
        try:
            self.zero = self.link.receive('ack', packet.data)
        except ValueError:
            return
        self.ack_at = time.monotonic()

    def fresh(self):
        return time.monotonic() - self.ack_at < .25

    def start_drive(self):
        if not self.fresh() or not self.zero or not self.confirm_hold():
            raise ValueError('Waiting for a fresh zero-wheel acknowledgement from the mobile UART receiver')
        self.gate.release()

    def confirm_hold(self):
        # Before the first drive, the arm already owns the wheel lock. Thereafter
        # a fresh zero acknowledgement AND the exclusive wheel lock are required.
        return self.gate.mode == 'arm' or (self.fresh() and self.zero and self.gate.acquire(arm=True))

    def publish(self, drive):
        velocity = self.guard.velocity if drive else (0., 0., 0.)
        duties = [motor.speed for motor in self.mixer.set_velocity(*velocity).data]
        self.publisher.publish(String(data=self.link.send('drive', duties)))

    def close(self):
        try:
            if self.mixer.context.ok():
                self.publish(False)
            if self.confirm_hold():
                self.gate.reserve_mobile(False)
        finally:
            self.mixer.destroy_node()
