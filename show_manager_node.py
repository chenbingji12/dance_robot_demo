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
import re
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
TURN_LEFT_COMMAND = "move 0.18 0 1.5 2"
TURN_RIGHT_COMMAND = "move 0.18 0 1.5 3"
# 场地中心流程：侧移与直走的目标距离、超时保护和停稳等待。
CENTER_SIDE_TARGET_MM = 75.0
CENTER_FORWARD_TARGET_MM = 20.0
CENTER_MOTION_TIMEOUT_SEC = 70.0
CENTER_SETTLE_SEC = 1.0
CENTER_FORWARD_COMMAND = "move 0.18 0 1.5 0"

# 播放开始后延迟一段时间再发机械臂节拍动作，确保 STM32 已收到 beat_start。
ARM_ACTION_START_DELAY_SEC = 0.5



class ShowManagerNode(Node):
    """Manage the DanceRobot show state."""

    def __init__(self):
        super().__init__("show_manager_node")

        # 完全匹配使用 1，前缀匹配使用 0。
        self.stm32_commands = {
            "robot has stopped": (1, self.stop_robot),
            "speed:": (0, self.move),
            "Current IMU Yaw:": (0, self.collect_IMU_yaw_callback),
            "Turn_Left_Or_Right_Task finish": (1, self.turn_to_correct_derection_finish_callback),
        }

        self.voice_events = {
            "move_center": self.move_center,
            "gesture_begin": self.gesture_begin,
            "music_recognize": self.music_recognize,
            "gesture_stop": self.gesture_stop,
            "bpm_begin": self.bpm_begin,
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
        self.music_beat_subscriber = self.create_subscription(
            String, "/music/status", self.music_status_callback, 10
        )
        # /music/status 上也会出现 analysis_ready，需要同样处理。
        self.music_status_analysis_subscriber = self.create_subscription(
            String, "/music/status", self.music_beat_status_callback, 10
        )
        self.music_play_publisher = self.create_publisher(
            String, "/music/play", 10
        )
        # 播放节点把 preloading / play_started / play_failed
        # 发在 /music/play_status，这里也要订阅一份。
        self.music_play_status_subscriber = self.create_subscription(
            String, "/music/play_status", self.music_beat_status_callback, 10
        )
        self.voice_uart_cmd=self.create_publisher(String, "/voice/event", 10)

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

        self.yaw_before_stand = ""  # 起立前IMU角度，保存为数值字符串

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
        self.arm_action_start_timer = None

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

    def bpm_begin(self):
        """语音直接开启节拍识别。"""
        self.start_beat_recognition("pure_music/" + self.DANCE_SONG_NAME)
        self.get_logger().info("已请求节拍分析: " + self.DANCE_SONG_NAME)

    def start_beat_recognition(self, song):
        song = song.strip()
        if not song:
            self.get_logger().warning("歌曲名为空，无法启动节拍分析")
            return

        self.beat_start_publisher.publish(String(data=song))
        self.get_logger().info("已请求节拍分析: " + song)

    # 播放的歌曲必须是绝对路径，播放脚本才不会去 音频库 里找。
    DANCE_SONG_NAME = "盛唐游.wav"
    DANCE_SONG_PATH = (
        "/home/orangepi/Desktop/competition/pure_music/盛唐游.wav"
    )

    def music_status_callback(self, msg):
        """处理音乐识别与节拍状态消息。"""
        status = msg.data.strip()

        if status.startswith("MUSIC_FINISHED"):
            self.voice_uart_cmd.publish(String(data="music_recognize_finish"))
            self.get_logger().info("音乐识别完成，请求节拍分析")

    def music_beat_status_callback(self, msg):
        """处理音乐识别与节拍状态消息。"""
        status = msg.data.strip()

        if status.startswith("analysis_ready:"):
            # 节拍分析完成，交给播放节点预加载并上传节拍数组。
            self.music_play_publisher.publish(String(data=self.DANCE_SONG_PATH))
            self.get_logger().info(
                "节拍分析完成，请求播放: " + self.DANCE_SONG_PATH
            )
            return

        if status.startswith("play_started:"):
            self.set_status("DANCE")
            # 播放节点与 beat_start 几乎同时下发，稍等再启动机械臂节拍动作，
            # 避免固件因为节拍还没启动而直接丢弃动作请求。
            self.arm_action_start_timer = self.create_timer(
                ARM_ACTION_START_DELAY_SEC, self.arm_action_start_callback
            )
            # 10 秒后，准备收集IMU数据
            self.collect_IMU_yaw=self.create_timer(10,self.collect_IMU_yaw)
            return

        if status.startswith("play_failed:"):
            self.get_logger().error("音乐播放失败: " + status)
            self.set_status("ERROR")

    def arm_action_start_callback(self):
        """延时后启动机械臂节拍动作。"""
        self.cancel_timer("arm_action_start_timer")
        self.publish_stm32_command("arm_action_2_bmp")
        self.publish_stm32_command("left_led_pattern_bpm 1")
        self.publish_stm32_command("right_led_pattern_bpm 5")

    def collect_IMU_yaw(self):
        
        self.cancel_timer("collect_IMU_yaw")
        self.get_logger().info("开始收集IMU数据")
        self.publish_stm32_command("get_imu_yaw")
        self.publish_stm32_command("flower_bpm")

    def begin_to_stand_callback(self):
        self.cancel_timer("begin_to_stand")
        self.publish_stm32_command("set 17 500 1000")
        self.publish_stm32_command("set 18 500 1000")
        self.publish_stm32_command("set 19 500 1000")
        self.publish_stm32_command("set 20 500 1000")
        self.publish_stm32_command("init_to_half_stand")
        # 2 秒后，让机器人转到合适角度
        self.turn_to_correct_derection=self.create_timer(2,self.turn_to_correct_derection_callback)

    def turn_to_correct_derection_callback(self):
        self.cancel_timer("turn_to_correct_derection")
        self.publish_stm32_command("target_yaw:"+self.yaw_before_stand)
        self.get_logger().info("机器人开始转到合适角度"+self.yaw_before_stand)

    def ready_move_left_callback(self):
        """开始左侧移阶段：先复位光流。此函数只调用一次。"""
        self.publish_stm32_command("left_led_pattern_bpm 3")
        self.publish_stm32_command("right_led_pattern_bpm 0")
        self.publish_stm32_command("long_led_bpm 1")
        self.cancel_timer("ready_move_left")
        self.request_center_flow_reset(self.move_to_correct_left_location_callback)
        self.get_logger().info("清零光流")
        self.move_to_correct_left_location = self.create_timer(0.02, self.move_to_correct_left_location_callback)

    def move_to_correct_left_location_callback(self):
        self.strattime1=time.monotonic()
        self.cancel_timer("move_to_correct_left_location")
        self.publish_stm32_command("move 0.18 0 1.5 2")
        self.get_logger().info("机器人开始向左移到指定位置")
        self.start_move_to_correct_left_location=self.create_timer(0.02,self.start_move_to_correct_left_location_callback)

    def start_move_to_correct_left_location_callback(self):
        if time.monotonic()-self.strattime1>=10:
            self.get_logger().info("未到达指定位置，超时")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_to_correct_left_location")
            #开始向前移动
            self.ready_move_forward=self.create_timer(0.02,self.ready_move_forward_callback)
        if self.y_mm<=-50:
            self.get_logger().info("已到达指定位置")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_to_correct_left_location")
            #开始向前移动
            self.ready_move_forward=self.create_timer(0.02,self.ready_move_forward_callback)

    def ready_move_forward_callback(self):
        """开始前进阶段：先复位光流。此函数只调用一次。"""
        self.publish_stm32_command("long_led_bpm 2")
        self.publish_stm32_command("left_led_pattern_bpm 2")
        self.cancel_timer("ready_move_forward")
        self.request_center_flow_reset(self.move_forward_callback)
        self.get_logger().info("清零光流")
        self.move_forward=self.create_timer(0.02,self.move_forward_callback)
            
    def move_forward_callback(self):
        self.strattime2=time.monotonic()
        self.cancel_timer("move_forward")
        self.publish_stm32_command("move 0.18 0 1.5 0")
        self.get_logger().info("机器人开始向前移到指定位置")
        self.start_move_forward=self.create_timer(0.02,self.start_move_forward_callback)
        
    def start_move_forward_callback(self):
        if time.monotonic()-self.strattime2>=10:
            self.get_logger().info("未到达指定位置，超时")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_forward")
            #开始向后移动
            self.sit_and_dance=self.create_timer(0.02,self.sit_and_dance_callback)
        if self.x_mm>=150:
            self.get_logger().info("已到达指定位置")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_forward")
            #坐下后舞动机械臂
            self.sit_and_dance=self.create_timer(0.02,self.sit_and_dance_callback)

    def sit_and_dance_callback(self):
        self.cancel_timer("sit_and_dance")
        self.get_logger().info("机器人开始舞动机械臂")
        self.publish_stm32_command("arm_action_2_bmp")
        #向右移动
        self.ready_move_right=self.create_timer(0.02,self.ready_move_right_callback)

    def ready_move_right_callback(self):
        """开始右侧移阶段：先复位光流。此函数只调用一次。"""
        self.publish_stm32_command("right_led_pattern_bpm 0")
        self.cancel_timer("ready_move_right")
        self.request_center_flow_reset(self.move_to_correct_right_location_callback)
        self.get_logger().info("清零光流")
        self.move_to_correct_right_location = self.create_timer(0.02, self.move_to_correct_right_location_callback)

    def move_to_correct_right_location_callback(self):
        """向右移到指定位置。"""
        self.strattime3=time.monotonic()
        self.cancel_timer("move_to_correct_right_location")
        self.publish_stm32_command("move 0.18 0 1.5 3")
        self.get_logger().info("机器人开始向右移到指定位置")
        self.start_move_to_correct_right_location=self.create_timer(0.02,self.start_move_to_correct_right_location_callback)

    def start_move_to_correct_right_location_callback(self):
        if time.monotonic()-self.strattime3>=10:
            self.get_logger().info("未到达指定位置，超时")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_to_correct_right_location")
            #开始向后移动
            self.ready_move_backward=self.create_timer(0.02,self.ready_move_backward_callback)
        if self.y_mm>=150:
            self.get_logger().info("已到达指定位置")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_to_correct_right_location")
            #开始向前移动
            self.ready_move_backward=self.create_timer(0.02,self.ready_move_backward_callback)

    def ready_move_backward_callback(self):
        """开始后退阶段：先复位光流。此函数只调用一次。"""
        self.publish_stm32_command("long_led 2")
        self.publish_stm32_command("left_led_pattern_bpm 2")
        self.cancel_timer("ready_move_backward")
        self.request_center_flow_reset(self.move_backward_callback)
        self.get_logger().info("清零光流")
        self.move_backward=self.create_timer(0.02,self.move_backward_callback)

    def move_backward_callback(self):
        """后退移到指定位置。"""
        self.strattime4=time.monotonic()
        self.cancel_timer("move_backward")
        self.publish_stm32_command("move 0.18 0 1.5 1")
        self.get_logger().info("机器人开始向后移到指定位置")
        self.start_move_backward=self.create_timer(0.02,self.start_move_backward_callback)

    def start_move_backward_callback(self):
        if time.monotonic()-self.strattime4>=10:
            self.get_logger().info("未到达指定位置，超时")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_backward")
            #开始向左移动
            self.ready_move_left2=self.create_timer(0.02,self.ready_move_left2_callback)
        if self.x_mm<=-150:
            self.get_logger().info("已到达指定位置")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_backward")
            #开始向左移动
            self.ready_move_left2=self.create_timer(0.02,self.ready_move_left2_callback)

    def ready_move_left2_callback(self):
        """开始左侧移阶段：先复位光流。此函数只调用一次。"""
        self.publish_stm32_command("left_led_pattern 3")
        self.publish_stm32_command("right_led_pattern 0")
        self.publish_stm32_command("long_led 1")
        self.cancel_timer("ready_move_left2")
        self.request_center_flow_reset(self.move_to_correct_left_location2_callback)
        self.get_logger().info("清零光流")
        self.move_to_correct_left_location2 = self.create_timer(0.02, self.move_to_correct_left_location2_callback)
    
    def move_to_correct_left_location2_callback(self):
        """向左移到指定位置。"""
        self.strattime5=time.monotonic()
        self.cancel_timer("move_to_correct_left_location2")
        self.publish_stm32_command("move 0.18 0 1.5 2")
        self.get_logger().info("机器人开始向左移到指定位置")
        self.start_move_to_correct_left_location2=self.create_timer(0.02,self.start_move_to_correct_left_location2_callback)

    def start_move_to_correct_left_location2_callback(self):
        if time.monotonic()-self.strattime5>=10:
            self.get_logger().info("未到达指定位置，超时")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_to_correct_left_location2")
            #开始向右移动
            self.ready_move_forward2=self.create_timer(0.02,self.ready_move_forward2_callback)
        if self.y_mm<=-150:
            self.get_logger().info("已到达指定位置")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_to_correct_left_location2")
            #开始向右移动
            self.ready_move_forward2=self.create_timer(0.02,self.ready_move_forward2_callback)

    def ready_move_forward2_callback(self):
        """开始前进阶段：先复位光流。此函数只调用一次。"""
        self.publish_stm32_command("long_led 2")
        self.publish_stm32_command("left_led_pattern_bpm 1")
        self.cancel_timer("ready_move_forward2")
        self.request_center_flow_reset(self.move_forward2_callback)
        self.get_logger().info("清零光流")
        self.move_forward2=self.create_timer(0.02,self.move_forward2_callback)

    def move_forward2_callback(self):
        """前进移到指定位置。"""
        self.strattime6=time.monotonic()
        self.cancel_timer("move_forward2")
        self.publish_stm32_command("move 0.18 0 1.5 0")
        self.get_logger().info("机器人开始向前移到指定位置")
        self.start_move_forward2=self.create_timer(0.02,self.start_move_forward2_callback)

    def start_move_forward2_callback(self):
        if time.monotonic()-self.strattime6>=10:
            self.get_logger().info("未到达指定位置，超时")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_forward2")
            #开始向左移动
            self.sit_and_dance2=self.create_timer(0.02,self.sit_and_dance2_callback)
        if self.x_mm>=150:
            self.get_logger().info("已到达指定位置")
            self.publish_stm32_command("stopmove")
            self.cancel_timer("start_move_forward2")
            #坐下后舞动机械臂
            self.sit_and_dance2=self.create_timer(0.02,self.sit_and_dance2_callback)

    def sit_and_dance2_callback(self):
        """坐下后舞动机械臂。"""
        self.publish_stm32_command("left_led_pattern_bpm 3")
        self.cancel_timer("sit_and_dance2")
        self.get_logger().info("机器人开始舞动机械臂")
        self.publish_stm32_command("arm_action_2_bmp")
        self.inverted_pendulum_prepare=self.create_timer(15,self.inverted_pendulum_prepare_callback)

    def inverted_pendulum_prepare_callback(self):
        """15 秒后准备倒立摆。"""
        self.cancel_timer("inverted_pendulum_prepare")
        self.get_logger().info("机器人开始倒立摆")
        self.inverted_pendulum_finish=self.create_timer(10,self.inverted_pendulum_finish_callback)

    def inverted_pendulum_finish_callback(self):
        """10 秒后完成倒立摆。"""
        self.cancel_timer("inverted_pendulum_finish")
        self.get_logger().info("机器人完成倒立摆")
        self.publish_stm32_command("inverted_pendulum_finish")
        self.publish_stm32_command("half_stand_to_init")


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
        # 5 秒后结算第一侧方向，再让机械臂转到 90° 并开始第二次统计。
        self.turn_arm_to_90 = self.create_timer(
            5, self.turn_arm_to_90_callback
        )
        # 13 秒后开始读爱莲说
        self.read_begin=self.create_timer(13,self.begin_read_callback)
        if not self.request_cross_vision(True):
            self.cancel_move_center_timers()
            self.set_status("ERROR")
            return
        self.set_status("MOVE_TO_CENTER")

    def begin_read_callback(self):
        self.voice_uart_cmd.publish(String(data="begin_read"))
        self.cancel_timer("read_begin")
        self.get_logger().info("开始读爱莲说")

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
            self.publish_stm32_command("half_stand_to_init")
            return

        if phase == "SIDE":
            if self.center_side_direction == "LEFT":
                reached = self.y_mm >= CENTER_SIDE_TARGET_MM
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
    def collect_IMU_yaw_callback(self, msg):
        """解析 STM32 回馈的 IMU 角度，只保留数值部分。"""
        match = re.search(r"[-+]?\d+(?:\.\d+)?", msg)
        if match is None:
            self.get_logger().warning("无法解析IMU角度: " + msg)
            return
        self.yaw_before_stand = match.group(0)
        self.get_logger().info("当前IMU角度: " + self.yaw_before_stand)
        # 收集IMU数据0.05秒后，开始起立
        self.begin_to_stand = self.create_timer(0.05, self.begin_to_stand_callback)

    def turn_to_correct_derection_finish_callback(self):
        self.cancel_timer("turn_to_correct_derection")
        self.get_logger().info("已正确方向")
        #向左移到指定位置
        self.ready_move_left = self.create_timer(0.02, self.ready_move_left_callback)

    '''
    ************************************************************************************************************
    语音事件处理函数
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
