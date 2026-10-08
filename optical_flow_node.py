# -*- coding: utf-8 -*-
"""通过 CH340 USB 转串口读取光流模块，并发布位移数据。

帧格式（19 字节，115200 8N1，模块上电后持续发送，无需初始化指令）：
    DF 15 00 55 | 包序号 | 0C | 12 字节负载 | 校验和
负载按小端解析：TOF 距离 2、TOF 强度 1、保留 1、
flow_x 2、flow_y 2、timespan 2、valid 1、version 1；
校验和为前面 18 个字节之和的低 8 位。
"""

import fcntl
import glob
import threading
import time

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


# 光流模块 UART 协议参数。
FRAME_HEADER = b"\xDF\x15\x00\x55"
FRAME_LENGTH = 19
PAYLOAD_LENGTH = 0x0C
RESERVED_VALUE = 0x03
VALID_VALUE = 245
BAUDRATE = 115200

# 端口探测：扫描 /dev/ttyUSB*，采样窗口内出现合法光流帧才认领该口。
SERIAL_GLOB = "/dev/ttyUSB*"
PROBE_SECONDS = 0.6
SERIAL_READ_TIMEOUT_SEC = 0.05
RETRY_INTERVAL_SEC = 2.0
RECONNECT_IDLE_SEC = 3.0
LOG_INTERVAL_SEC = 5.0


def scan_frames(buffer):
    """从缓冲区中取出所有合法光流帧，并保留可能不完整的尾部数据。"""
    frames = []
    index = 0
    limit = len(buffer)
    while index + FRAME_LENGTH <= limit:
        if (
            buffer[index:index + len(FRAME_HEADER)] != FRAME_HEADER
            or buffer[index + 5] != PAYLOAD_LENGTH
        ):
            index += 1
            continue
        frame = bytes(buffer[index:index + FRAME_LENGTH])
        if (sum(frame[:FRAME_LENGTH - 1]) & 0xFF) != frame[FRAME_LENGTH - 1]:
            index += 1
            continue
        frames.append(frame)
        index += FRAME_LENGTH
    del buffer[:index]
    return frames


def probe_flow_frames(port, seconds):
    """在给定时间窗口内统计合法光流帧数量，用于判断是否为光流口。"""
    buffer = bytearray()
    deadline = time.monotonic() + seconds
    count = 0
    while time.monotonic() < deadline:
        try:
            data = port.read(512)
        except (OSError, serial.SerialException):
            return count
        if not data:
            continue
        buffer.extend(data)
        count += len(scan_frames(buffer))
    return count


class OpticalFlowNode(Node):
    """使用 CH340 串口读取光流模块，并按帧发布位移数据。"""

    def __init__(self):
        super().__init__("optical_flow_node")

        self.publisher = self.create_publisher(String, "/optical_flow/data", 10)
        self.reset_service = self.create_service(
            Trigger, "/optical_flow/reset", self.reset_callback
        )

        # 累计位移与串口句柄会被后台线程和 ROS 回调同时访问。
        self.data_lock = threading.Lock()
        self.total_x = 0.0
        self.total_y = 0.0

        self.serial_port = None
        self.serial_path = ""
        self.frame_buffer = bytearray()
        self.last_error_time = 0.0
        self.last_frame_time = 0.0
        self.frame_count = 0
        self.last_report_time = time.monotonic()
        self.running = True

        self.reader_thread = threading.Thread(
            target=self.run_reader, daemon=True
        )
        self.reader_thread.start()
        self.get_logger().info("光流节点启动，等待探测 CH340 光流串口")

    def log_error_throttled(self, message):
        """限制错误日志频率，避免重试时刷屏。"""
        now = time.monotonic()
        if now - self.last_error_time >= RETRY_INTERVAL_SEC:
            self.get_logger().error(message)
            self.last_error_time = now

    def interruptible_sleep(self, seconds):
        """可被退出打断的休眠，避免析构时长时间等待。"""
        deadline = time.monotonic() + seconds
        while self.running and time.monotonic() < deadline:
            time.sleep(0.05)

    def run_reader(self):
        """后台线程：负责选口、持续读帧，并在断开后自动重连。"""
        while self.running:
            if self.serial_port is None:
                if not self.connect_device():
                    self.interruptible_sleep(RETRY_INTERVAL_SEC)
                    continue
            try:
                self.read_loop()
            except Exception as error:
                self.log_error_throttled(
                    f"光流串口读取异常，稍后重连：{error}"
                )
            finally:
                self.close_serial()
            if self.running:
                self.interruptible_sleep(1.0)

    def connect_device(self):
        """扫描 USB 串口，认领能收到合法光流帧的那一个。"""
        candidates = sorted(glob.glob(SERIAL_GLOB))
        if not candidates:
            self.log_error_throttled(
                "未找到 /dev/ttyUSB* 串口，等待 CH340 插入后自动重试"
            )
            return False

        for path in candidates:
            port = self.try_claim_port(path)
            if port is None:
                continue
            self.serial_port = port
            self.serial_path = path
            self.frame_buffer = bytearray()
            self.last_frame_time = time.monotonic()
            self.get_logger().info(f"光流串口已连接：{path}")
            return True

        self.log_error_throttled(
            "已扫描 USB 串口，未发现光流模块数据，稍后重试"
        )
        return False

    def try_claim_port(self, path):
        """独占打开候选串口并采样，只有出现合法光流帧才认领。"""
        port = None
        try:
            port = serial.Serial(
                path, baudrate=BAUDRATE, timeout=SERIAL_READ_TIMEOUT_SEC
            )
            # flock 用于和语音节点互斥：同一串口不允许被两个节点同时打开，
            # 否则实测会报 multiple access on port 并互相打断读取。
            fcntl.flock(port.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (OSError, serial.SerialException):
            if port is not None:
                port.close()
            return None

        if probe_flow_frames(port, PROBE_SECONDS) > 0:
            return port

        port.close()
        return None

    def read_loop(self):
        """持续读取串口数据；长时间收不到合法帧时主动断开重连。"""
        while self.running and self.serial_port is not None:
            data = self.serial_port.read(512)
            now = time.monotonic()
            if data:
                self.frame_buffer.extend(data)
                for frame in scan_frames(self.frame_buffer):
                    self.handle_frame(frame, now)
            if now - self.last_frame_time >= RECONNECT_IDLE_SEC:
                self.log_error_throttled("长时间未收到光流数据，重新探测串口")
                return
            self.report_rate(now)

    def report_rate(self, now):
        """定期打印帧率，便于确认链路是否正常。"""
        elapsed = now - self.last_report_time
        if elapsed < LOG_INTERVAL_SEC:
            return
        rate = self.frame_count / elapsed
        self.get_logger().info(
            f"光流帧率：{rate:.1f} Hz"
            f"（累计 {self.frame_count} 帧，端口 {self.serial_path}）"
        )
        self.frame_count = 0
        self.last_report_time = now

    def int16_le(self, data, index):
        """按小端读取有符号 16 位整数。"""
        value = data[index] | (data[index + 1] << 8)
        return value - 0x10000 if value & 0x8000 else value

    def handle_frame(self, frame, now):
        """解析一帧数据，计算本帧位移并累计，然后发布。"""
        payload = frame[6:18]
        if payload[3] != RESERVED_VALUE:
            return

        tof_mm = payload[0] | (payload[1] << 8)
        flow_x = self.int16_le(payload, 4)
        flow_y = self.int16_le(payload, 6)
        dt_us = payload[8] | (payload[9] << 8)
        valid = payload[10] == VALID_VALUE

        # 积分数据除以 10000 后为弧度，再乘离地高度得到位移。
        dx_mm = flow_x / 10000.0 * tof_mm
        dy_mm = flow_y / 10000.0 * tof_mm

        with self.data_lock:
            if valid and tof_mm > 0:
                self.total_x += dx_mm
                self.total_y += dy_mm
            else:
                dx_mm = 0.0
                dy_mm = 0.0
            total_x = self.total_x
            total_y = self.total_y

        self.last_frame_time = now
        self.frame_count += 1
        self.publish_data(
            valid, tof_mm, dx_mm, dy_mm, dt_us, total_x, total_y
        )

    def publish_data(
        self, valid, tof_mm, dx_mm, dy_mm, dt_us, total_x, total_y
    ):
        """把光流数据和累计位置发布为 String。"""
        message = String()
        message.data = (
            f"valid:{int(valid)},bus:{self.serial_path},"
            f"tof_mm:{tof_mm},height_mm:{tof_mm},"
            f"dx_mm:{dx_mm:.2f},dy_mm:{dy_mm:.2f},"
            f"x_mm:{total_x:.2f},y_mm:{total_y:.2f},"
            f"dt_us:{dt_us}"
        )
        self.publisher.publish(message)

    def reset_callback(self, request, response):
        """清零累计 X/Y 位移。"""
        del request
        with self.data_lock:
            self.total_x = 0.0
            self.total_y = 0.0
        response.success = True
        response.message = "optical flow position reset"
        self.get_logger().info("光流累计位置已清零")
        return response

    def close_serial(self):
        """关闭当前串口并清除连接状态，句柄释放后其它节点可接管该口。"""
        port = self.serial_port
        self.serial_port = None
        self.serial_path = ""
        self.frame_buffer = bytearray()
        if port is not None:
            try:
                port.close()
            except OSError:
                pass

    def destroy_node(self):
        """退出节点时停止读取线程并关闭串口。"""
        self.running = False
        self.reader_thread.join(timeout=2.0)
        self.close_serial()
        return super().destroy_node()


def main(args=None):
    """ROS2 节点主函数。"""
    rclpy.init(args=args)
    node = OpticalFlowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()