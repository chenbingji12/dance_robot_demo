#重新编译并重启launch文件的命令：
'''
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select dance_robot_demo
source ~/ros2_ws/install/setup.bash
'''

'''
pkill -f 'ros2 launch dance_robot_demo'
pkill -f '/dance_robot_demo/lib/dance_robot_demo/'
sleep 2
'''

'''
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch dance_robot_demo demo.launch.py
'''

#主控节点，管理舞蹈机器人的状态机。
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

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

# 十字点方向统计：机械臂转动后忽略过渡帧的时长，以及判定后延时发送指令。
CROSS_TRANSITION_IGNORE_SEC = 1.0
CROSS_TURN_DELAY_SEC = 2.0
# 判定后发送的侧移指令。
TURN_LEFT_COMMAND = "move 0.18 1.5 2"
TURN_RIGHT_COMMAND = "move 0.18 1.5 3"
# 场地中心流程：侧移与直走的目标距离、超时保护和停稳等待。
CENTER_SIDE_TARGET_MM = 200.0
CENTER_FORWARD_TARGET_MM = 200.0
CENTER_MOTION_TIMEOUT_SEC = 8.0
CENTER_SETTLE_SEC = 1.0
CENTER_FORWARD_COMMAND = "move 0.18 0 1.5 0"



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
            "music_recognize": self.music_recognize,
            "gesture_stop": self.gesture_stop,
        }

        self.gesture_commands = {
            "open": "flower_open",
            "close": "flower_close",
            "1": "arm_action_1",
            "2": "arm_action_2",
            "3": "init_to_half_stand",
            "4": "half_stand_to_init",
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
        self.cross_subscriber = self.create_subscription(
            String, "/vision/cross", self.cross_topic_callback, 10
        )
        self.optical_flow_subscriber = self.create_subscription(
            String, "/optical_flow/data", self.optical_flow_topic_callback, 10
        )
        self.beat_start_publisher = self.create_publisher(
        String, "/music/beat_start", 10
        )

        self.vision_client = self.create_client(SetBool, "/vision/start")
        self.optical_flow_reset_pending = False
        self.move_to_center_timer = None

        self.cross_vision_client = self.create_client(
            SetBool, "/vision/cross/start"
        )
        self.optical_flow_reset_service = self.create_client(Trigger, "/optical_flow/reset")
        self.music_recognize_client = self.create_client(
            SetBool, "/music/recognize"
        )

        self.vision_request_pending = False
        self.cross_vision_request_pending = False
        self.cross_vision_pending_enabled = None
        self.music_request_pending = False

        self.x_mm = 0.0
        self.y_mm = 0.0

        # 场地中心流程使用的方向统计和定时器。
        self.cross_window_active = False
        self.cross_window_start = 0.0
        self.cross_window_ignore_until = 0.0
        self.cross_window_counts = {"LEFT": 0, "RIGHT": 0}
        self.cross_window_last = None
        self.side1 = None
        self.side2 = None
        self.pending_turn_command = None
        self.pending_side_direction = None
        # 场地中心侧移/直走阶段状态。
        self.center_phase = None
        self.center_phase_start = 0.0
        self.center_side_direction = None
        self.center_side_command = None
        self.turn_arm_to_90 = None
        self.reset_arm = None
        self.start_move_to_center = None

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

    def cross_topic_callback(self, message):
        """统计当前窗口内的十字点方向，少数服从多数。"""
        result = message.data.strip().upper()
        if result not in ("LEFT", "RIGHT"):
            self.get_logger().warning(
                "unknown cross direction: " + message.data
            )
            return

        if not self.cross_window_active:
            return
        if time.monotonic() < self.cross_window_ignore_until:
            return

        self.cross_window_counts[result] += 1
        self.cross_window_last = result

    def reset_cross_side(self):
        """清空十字点方向统计。"""
        self.cross_window_active = False
        self.cross_window_start = 0.0
        self.cross_window_ignore_until = 0.0
        self.cross_window_counts = {"LEFT": 0, "RIGHT": 0}
        self.cross_window_last = None
        self.side1 = None
        self.side2 = None
        self.pending_turn_command = None

    def start_cross_window(self, ignore_sec=0.0):
        """开始一个新的方向统计窗口。"""
        now = time.monotonic()
        self.cross_window_active = True
        self.cross_window_start = now
        self.cross_window_ignore_until = now + max(ignore_sec, 0.0)
        self.cross_window_counts = {"LEFT": 0, "RIGHT": 0}
        self.cross_window_last = None

    def finish_cross_window(self, label):
        """结束当前窗口并按多数结果返回 LEFT / RIGHT，平票取最后一条。"""
        left = self.cross_window_counts["LEFT"]
        right = self.cross_window_counts["RIGHT"]
        last = self.cross_window_last
        self.cross_window_active = False

        if left == 0 and right == 0:
            result = None
        elif left > right:
            result = "LEFT"
        elif right > left:
            result = "RIGHT"
        else:
            result = last

        self.get_logger().info(
            f"十字点窗口 {label}: LEFT={left}, RIGHT={right}, "
            f"last={last}, result={result}"
        )
        return result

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

    def request_cross_vision(self, enabled):
        """异步请求十字点识别启动或停止，服务不可用时返回 False。"""
        if self.cross_vision_request_pending:
            # 有请求在飞时记住最新目标，等回调回来再补发。
            self.cross_vision_pending_enabled = enabled
            self.get_logger().info(
                "cross vision request pending, queued: " + str(enabled)
            )
            return True
        if not self.cross_vision_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error(
                "service /vision/cross/start is unavailable"
            )
            return False

        request = SetBool.Request()
        request.data = enabled
        self.cross_vision_request_pending = True
        self.cross_vision_pending_enabled = None
        future = self.cross_vision_client.call_async(request)
        future.add_done_callback(
            lambda result: self.cross_vision_response_callback(result, enabled)
        )
        return True

    def cross_vision_response_callback(self, future, enabled):
        """处理十字点视觉 Service 响应。"""
        self.cross_vision_request_pending = False
        response = None
        error = None
        try:
            response = future.result()
        except Exception as exception:
            error = exception

        if error is not None:
            self.get_logger().error(
                "cross vision service failed: " + str(error)
            )
            if enabled:
                self.abort_move_center("十字点识别启动异常")
        elif not response.success:
            self.get_logger().error(
                "cross vision failed: " + response.message
            )
            if enabled:
                self.abort_move_center("十字点识别启动失败")
        else:
            self.get_logger().info(response.message)

        queued = self.cross_vision_pending_enabled
        self.cross_vision_pending_enabled = None
        if queued is not None and queued != enabled:
            self.request_cross_vision(queued)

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

    def gesture_stop(self):
        """请求停止手势识别。"""
        self.request_vision(False)

    def cancel_timer(self, name):
        """取消并销毁指定名字的定时器。"""
        timer = getattr(self, name)
        if timer is None:
            return
        timer.cancel()
        self.destroy_timer(timer)
        setattr(self, name, None)

    def cancel_move_center_timers(self):
        """取消场地中心流程里的全部定时器。"""
        self.cancel_timer("turn_arm_to_90")
        self.cancel_timer("reset_arm")
        self.cancel_timer("start_move_to_center")
        self.cancel_timer("move_to_center_timer")

    def abort_move_center(self, reason):
        """中止场地中心流程，停视觉并进入错误状态。"""
        self.get_logger().error("move_center 中止: " + reason)
        self.cancel_move_center_timers()
        self.request_cross_vision(False)
        self.set_status("ERROR")

    def optical_flow_topic_callback(self, msg):
        """解析光流消息，更新累计 X 位移。"""
        try:
            fields = dict(
                item.split(":", 1)
                for item in msg.data.split(",")
                if ":" in item
            )
            self.x_mm = float(fields["x_mm"])
            self.y_mm = float(fields["y_mm"])
        except (KeyError, ValueError):
            self.get_logger().warning(
                "无法解析光流数据中的 x_mm 或 y_mm: " + msg.data
            )
    
    def reset_optical_flow_sync(self):
        if not self.optical_flow_reset_service.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("服务 /optical_flow/reset 不可用")
            return False

        response = self.optical_flow_reset_service.call(Trigger.Request())
        if not response.success:
            self.get_logger().error("光流复位失败: " + response.message)
            return False

        return True

    '''
    ******************************************************************************************************
    音乐识别流程代码
    **************************************************************************************************
    '''

    def request_music_recognition(self, enabled):
        """异步请求音乐识别启动或停止，避免阻塞状态机。"""
        if self.music_request_pending:
            self.get_logger().warning("music request is still pending")
            return
        if not self.music_recognize_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error(
                "service /music/recognize is unavailable"
            )
            self.set_status("ERROR")
            return

        request = SetBool.Request()
        request.data = enabled
        self.music_request_pending = True
        future = self.music_recognize_client.call_async(request)
        future.add_done_callback(
            lambda result: self.music_response_callback(result, enabled)
        )

    def music_response_callback(self, future, enabled):
        """处理音乐识别 Service 响应。"""
        self.music_request_pending = False
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().error("music service failed: " + str(error))
            self.set_status("ERROR")
            return
        if not response.success:
            self.get_logger().error(
                "music operation failed: " + response.message
            )
            self.set_status("ERROR")
            return
        self.set_status("MUSIC_RECOGNITION" if enabled else "WAIT_SHOW")
        self.get_logger().info(response.message)

    def music_recognize(self):
        # 开启音乐识别
        self.request_music_recognition(True)

    '''
    ********************************************************************************************************
    开启节拍识别，识别完开始跳舞
    ****************************************************************************************************
    '''
    '''
    *******************************************************************************************************
    循迹流程代码
    *********************************************************************************************
    '''

    def move_center(self):
        """进入场地中心流程。"""
        self.set_status("SEARCH_CENTER")
        self.cancel_move_center_timers()
        self.reset_center_motion()
        self.reset_cross_side()
        self.start_cross_window()
        self.publish_stm32_command("set 17 90 1000")
        self.publish_stm32_command("set 18 380 1000")
        self.publish_stm32_command("set 20 740 1000")
        self.turn_arm_to_90 = self.create_timer(
            5, self.turn_arm_to_90_callback
        )
        if not self.request_cross_vision(True):
            self.cancel_move_center_timers()
            self.set_status("ERROR")
            return
        self.set_status("MOVE_TO_CENTER")

    def turn_arm_to_90_callback(self):
        """5 秒后结算第一侧方向，再让机械臂转到 90° 并开始第二次统计。"""
        self.cancel_timer("turn_arm_to_90")
        self.side1 = self.finish_cross_window("1")
        self.publish_stm32_command("set 17 500 1000")
        # 机械臂转动期间丢弃过渡帧，稳定后再开始第二次统计。
        self.start_cross_window(CROSS_TRANSITION_IGNORE_SEC)
        self.reset_arm = self.create_timer(5, self.reset_arm_callback)

    def reset_arm_callback(self):
        """5 秒后机械臂回中，结算第二侧方向并判定转向。"""
        self.cancel_timer("reset_arm")
        # 机械臂仍在 90°，先结算第二次统计再回中。
        self.side2 = self.finish_cross_window("2")
        self.publish_stm32_command("set 17 500 1000")
        self.publish_stm32_command("set 18 500 1000")
        self.publish_stm32_command("set 19 500 1000")
        self.publish_stm32_command("set 20 500 1000")
        self.request_cross_vision(False)
        self.evaluate_center_sides()

    def evaluate_center_sides(self):
        """按两次识别结果决定转向指令，相同或无数据时默认左转。"""
        side1 = self.side1
        side2 = self.side2
        self.get_logger().info(
            f"场地方向判定: side1={side1}, side2={side2}"
        )

        if side1 == "LEFT" and side2 == "RIGHT":
            command = TURN_LEFT_COMMAND
            direction = "LEFT"
            reason = "场地在机器人左边"
        elif side1 == "RIGHT" and side2 == "LEFT":
            command = TURN_RIGHT_COMMAND
            direction = "RIGHT"
            reason = "场地在机器人右边"
        else:
            command = TURN_LEFT_COMMAND
            direction = "LEFT"
            reason = f"两次方向未构成相反: side1={side1}, side2={side2}"

        self.pending_turn_command = command
        self.pending_side_direction = direction
        self.get_logger().info(
            f"{reason}，将发送 {command}"
        )
        self.start_move_to_center = self.create_timer(
            CROSS_TURN_DELAY_SEC, self.start_move_to_center_callback
        )

    def reset_center_motion(self):
        """清空侧移与直走的阶段状态，避免残留状态影响新流程。"""
        self.center_phase = None
        self.center_phase_start = 0.0
        self.center_side_direction = None
        self.center_side_command = None
        self.pending_side_direction = None

    def start_move_to_center_callback(self):
        """2 秒后复位光流，准备发送侧移指令。"""
        self.cancel_timer("start_move_to_center")
        command = self.pending_turn_command
        direction = self.pending_side_direction
        self.pending_turn_command = None
        self.pending_side_direction = None
        if command is None or direction is None:
            self.get_logger().warning("没有待发送的侧移指令")
            return

        self.center_side_command = command
        self.center_side_direction = direction
        self.center_phase = "SIDE_PENDING"
        self.request_center_flow_reset(self.begin_center_side)

    def request_center_flow_reset(self, on_success):
        """异步复位光流累计位移，成功后执行 on_success。"""
        if self.optical_flow_reset_pending:
            self.get_logger().warning("光流复位请求仍在处理中")
            return
        if not self.optical_flow_reset_service.service_is_ready():
            self.get_logger().error("服务 /optical_flow/reset 不可用")
            self.publish_stm32_command("stopmove")
            return

        self.optical_flow_reset_pending = True
        future = self.optical_flow_reset_service.call_async(Trigger.Request())
        future.add_done_callback(
            lambda result: self.center_flow_reset_callback(result, on_success)
        )

    def center_flow_reset_callback(self, future, on_success):
        """处理光流复位响应，成功后继续下一步动作。"""
        self.optical_flow_reset_pending = False

        try:
            response = future.result()
        except Exception as error:
            self.get_logger().error("光流复位服务调用失败: " + str(error))
            self.publish_stm32_command("stopmove")
            return

        if not response.success:
            self.get_logger().error("光流复位失败: " + response.message)
            self.publish_stm32_command("stopmove")
            return

        self.x_mm = 0.0
        self.y_mm = 0.0
        on_success()

    def begin_center_side(self):
        """光流清零后发送侧移指令，并开始 SIDE 阶段计时。"""
        self.center_phase = "SIDE"
        self.center_phase_start = time.monotonic()
        self.publish_stm32_command(self.center_side_command)
        self.move_to_center_timer = self.create_timer(
            0.02, self.move_to_center_timeout_callback
        )

    def begin_center_forward(self):
        """光流清零后发送直走指令，并开始 FORWARD 阶段计时。"""
        self.center_phase = "FORWARD"
        self.center_phase_start = time.monotonic()
        self.publish_stm32_command(CENTER_FORWARD_COMMAND)
        self.move_to_center_timer = self.create_timer(
            0.02, self.move_to_center_timeout_callback
        )

    def move_to_center_timeout_callback(self):
        """每 20ms 检查一次光流数据，按阶段推进侧移与直走。"""
        phase = self.center_phase
        if phase is None:
            self.cancel_timer("move_to_center_timer")
            return

        elapsed = time.monotonic() - self.center_phase_start
        if elapsed > CENTER_MOTION_TIMEOUT_SEC:
            self.get_logger().error(
                f"场地中心 {phase} 阶段超时（{CENTER_MOTION_TIMEOUT_SEC}s），已停车"
            )
            self.cancel_timer("move_to_center_timer")
            self.reset_center_motion()
            self.publish_stm32_command("stopmove")
            return

        if phase == "SIDE":
            if self.center_side_direction == "LEFT":
                reached = self.y_mm <= -CENTER_SIDE_TARGET_MM
            else:
                reached = self.y_mm >= CENTER_SIDE_TARGET_MM
            if reached:
                self.publish_stm32_command("stopmove")
                self.center_phase = "SETTLE"
                self.center_phase_start = time.monotonic()
            return

        if phase == "SETTLE":
            if elapsed < CENTER_SETTLE_SEC:
                return
            # 停稳后再次清零光流，为直走做准备。
            self.cancel_timer("move_to_center_timer")
            self.center_phase = "FORWARD_PENDING"
            self.center_phase_start = time.monotonic()
            self.request_center_flow_reset(self.begin_center_forward)
            return

        # FORWARD 阶段：等待累计前进距离到位。
        if self.x_mm >= CENTER_FORWARD_TARGET_MM:
            self.cancel_timer("move_to_center_timer")
            self.center_phase = None
            self.publish_stm32_command("stopmove")
            self.publish_stm32_command("half_stand_to_init")



    '''
    ************************************************************************************************************
    STM32反馈后执行的函数
    ************************************************************************************************************
    '''

    def gesture_stop(self):
        """请求停止手势识别。"""
        self.request_vision(False)

    def destroy_node(self):
        self.cancel_move_center_timers()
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
