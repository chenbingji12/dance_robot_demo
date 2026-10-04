import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

ROBOT_STATUS = {
    "WAIT_READY": 0,
    "READY": 1,
    "SEARCH_CENTER": 2,
    "MOVE_TO_CENTER": 3,
    "WAIT_SHOW": 4,
    "GESTURE": 5,
    "MUSIC_RECOGNITION": 6,
    "DANCE": 7,
    "END": 8,
    "ERROR": 9,
}


class ShowManagerNode(Node):
    """Manage the DanceRobot show state."""

    def __init__(self):
        super().__init__("show_manager_node")

        # 完全匹配使用 1，前缀匹配使用 0。
        self.stm32_commands = {
            "robot has stopped": (1, self.stop_robot),
            "speed:": (0, self.move),
        }

        self.voice_events = {
            "move_center": self.move_center,
            "gesture_begin": self.gesture_begin,
        }

        self.gesture_commands = {
            "open": "gesture:open",
            "close": "gesture:close",
            "1": "gesture:1",
            "2": "gesture:2",
            "3": "gesture:3",
            "4": "gesture:4",
        }

        self.stm32_command_publisher = self.create_publisher(
            String, "/stm32/command_publish", 10
        )
        self.stm32_command_subscriber = self.create_subscription(
            String,
            "/stm32/command_receive",
            self.stm32_command_callback,
            10,
        )
        self.voice_event_subscriber = self.create_subscription(
            String, "/voice/event", self.voice_event_callback, 10
        )
        self.gesture_subscriber = self.create_subscription(
            String, "/vision/gesture", self.gesture_topic_callback, 10
        )

        self.vision_client = self.create_client(SetBool, "/vision/start")
        self.vision_request_pending = False
        self.robot_status = "WAIT_READY"
        self.error_timer = self.create_timer(0.02, self.check_error)
        self.get_logger().info("show_manager_node started")

    def set_status(self, status):
        """统一修改机器人状态。"""
        if status not in ROBOT_STATUS:
            self.get_logger().error("unknown robot status: " + status)
            self.robot_status = "ERROR"
            return
        if self.robot_status != status:
            self.get_logger().info(
                "status: " + self.robot_status + " -> " + status
            )
            self.robot_status = status

    def check_error(self):
        """错误状态下通知 STM32。"""
        if self.robot_status == "ERROR":
            self.publish_stm32_command("ROS2_ERROR")

    def stm32_command_callback(self, message):
        """处理 STM32 返回的字符串。"""
        command = message.data.strip()
        handler = self.find_command_handler(command)
        if handler is None:
            self.get_logger().warning(
                "unknown STM32 string: " + command
            )
            return
        callback, parameter = handler
        if parameter is None:
            callback()
        else:
            callback(parameter)

    def find_command_handler(self, command):
        """按命令表查找完全匹配或前缀匹配的回调。"""
        for key, (match_type, callback) in self.stm32_commands.items():
            if match_type == 1 and command == key:
                return callback, None
            if match_type == 0 and command.startswith(key):
                return callback, command[len(key):].strip()
        return None

    def voice_event_callback(self, message):
        """处理语音模块事件。"""
        event = message.data.strip()
        callback = self.voice_events.get(event)
        if callback is None:
            self.get_logger().warning("unknown voice event: " + event)
            return
        callback()

    def gesture_topic_callback(self, message):
        """GESTURE 状态下才转发手势。"""
        gesture = message.data.strip()
        if self.robot_status != "GESTURE":
            self.get_logger().info(
                "ignore gesture in state " + self.robot_status
            )
            return
        command = self.gesture_commands.get(gesture)
        if command is None:
            self.get_logger().warning("unknown gesture: " + gesture)
            return
        self.publish_stm32_command(command)

    def request_vision(self, enabled):
        """异步请求视觉节点启动或停止。"""
        if self.vision_request_pending:
            self.get_logger().warning("vision request is still pending")
            return
        if not self.vision_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error("service /vision/start is unavailable")
            self.set_status("ERROR")
            return

        request = SetBool.Request()
        request.data = enabled
        self.vision_request_pending = True
        future = self.vision_client.call_async(request)
        future.add_done_callback(
            lambda result: self.vision_response_callback(result, enabled)
        )

    def vision_response_callback(self, future, enabled):
        """处理视觉 Service 响应。"""
        self.vision_request_pending = False
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().error("vision service failed: " + str(error))
            self.set_status("ERROR")
            return
        if not response.success:
            self.get_logger().error(
                "vision operation failed: " + response.message
            )
            self.set_status("ERROR")
            return
        self.set_status("GESTURE" if enabled else "WAIT_SHOW")
        self.get_logger().info(response.message)

    def publish_stm32_command(self, command):
        """发布一条发给 STM32 的命令。"""
        self.stm32_command_publisher.publish(String(data=command))
        self.get_logger().info("send STM32: " + command)

    def stop_robot(self):
        """处理 STM32 的停止反馈。"""
        self.get_logger().info("STM32 reports robot stopped")

    def move(self, parameter):
        """解析 speed:linear angular 反馈。"""
        parts = parameter.split()
        if len(parts) != 2:
            self.get_logger().warning("bad speed parameters: " + parameter)
            return
        try:
            linear = float(parts[0])
            angular = float(parts[1])
        except ValueError:
            self.get_logger().warning("speed parameters are not numbers")
            return
        self.get_logger().info(
            f"speed feedback: linear={linear}, angular={angular}"
        )

    def gesture_begin(self):
        """请求启动手势识别。"""
        self.request_vision(True)

    def move_center(self):
        """进入场地中心流程。"""
        self.set_status("MOVE_TO_CENTER")
        self.publish_stm32_command("move_center")

    def destroy_node(self):
        self.get_logger().info("show_manager_node stopped")
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ShowManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

