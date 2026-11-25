import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from robot_interfaces.msg import RobotStatus
from robot_interfaces.srv import SetMode
from std_srvs.srv import Trigger

IDLE = RobotStatus.MODE_IDLE
TELEOP = RobotStatus.MODE_TELEOP
AUTONOMOUS = RobotStatus.MODE_AUTONOMOUS
ERROR = RobotStatus.MODE_ERROR

MODE_NAMES = {IDLE: 'IDLE', TELEOP: 'TELEOP', AUTONOMOUS: 'AUTONOMOUS', ERROR: 'ERROR'}

# current mode -> modes it may switch to
ALLOWED_TRANSITIONS = {
    IDLE:       {TELEOP, AUTONOMOUS, ERROR},
    TELEOP:     {IDLE, AUTONOMOUS, ERROR},
    AUTONOMOUS: {IDLE, TELEOP, ERROR},
    ERROR:      {IDLE},              # after a fault, you must reset through IDLE
}

MIN_BATTERY_FOR_AUTONOMY = 0.20


class RobotState(Node):
    def __init__(self):
        super().__init__('robot_state')
        self.mode = IDLE
        self.battery = 1.0

        self.status_pub = self.create_publisher(RobotStatus, 'robot_status', 10)
        self.mode_srv = self.create_service(SetMode, 'set_mode', self.handle_set_mode)
        self.charge_srv = self.create_service(Trigger, 'charge', self.handle_charge)
        self.timer = self.create_timer(0.5, self.publish_status)
        self.get_logger().info('robot_state ready (mode=IDLE, battery=100%)')

    # ---------------- periodic status ----------------
    def publish_status(self):
        if self.mode != IDLE:
            self.battery = max(0.0, self.battery - 0.01)   # drains only while working

        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.robot_name = 'sim_bot'
        msg.mode = self.mode
        msg.battery_percentage = self.battery
        if self.battery < MIN_BATTERY_FOR_AUTONOMY:
            msg.active_warnings.append('LOW_BATTERY')
        self.status_pub.publish(msg)

    # ---------------- services ----------------
    def handle_set_mode(self, request, response):
        current, target = self.mode, request.mode
        response.previous_mode = current

        if target not in MODE_NAMES:
            response.success = False
            response.message = f'unknown mode {target}'
        elif target == current:
            response.success = True                      # idempotent: asking twice is fine
            response.message = f'already in {MODE_NAMES[current]}'
        elif target not in ALLOWED_TRANSITIONS[current]:
            response.success = False
            response.message = f'{MODE_NAMES[current]} -> {MODE_NAMES[target]} not allowed'
        elif target == AUTONOMOUS and self.battery < MIN_BATTERY_FOR_AUTONOMY:
            response.success = False
            response.message = f'battery too low for autonomy ({self.battery:.0%})'
        else:
            self.mode = target
            response.success = True
            response.message = f'{MODE_NAMES[current]} -> {MODE_NAMES[target]}'

        log = self.get_logger().info if response.success else self.get_logger().warn
        log(f'set_mode (reason: "{request.reason}"): {response.message}')
        return response                                   # ALWAYS return the response

    def handle_charge(self, request, response):          # Trigger: empty request
        if self.mode != IDLE:
            response.success = False
            response.message = 'can only charge in IDLE'
        else:
            self.battery = 1.0
            response.success = True
            response.message = 'battery charged to 100%'
        return response


def main():
    rclpy.init()
    node = RobotState()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()