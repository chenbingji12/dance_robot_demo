import os
import time

import rclpy
import wiringpi
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


# 光流模块固定使用 7 位 I2C 地址 0x31。
I2C_ADDRESS = 0x31
START_REGISTER = 0x00
READ_LENGTH = 13

# 按顺序探测系统中可能存在的 I2C 设备文件。
# 光流模块固定连接到香橙派 I2C1。
I2C_BUS_LIST = ["/dev/i2c-1"]

EXPECTED_DEVICE_ID = 0x15
VALID_VALUE = 245
RETRY_INTERVAL_SEC = 2.0


class OpticalFlowNode(Node):
    """使用官方 wiringPi 读取光流模块，并发布位移数据。"""

    def __init__(self):
        super().__init__("optical_flow_node")
        wiringpi.wiringPiSetupSys()

        # fd 小于 0 表示当前未连接到光流模块。
        self.i2c_fd = -1
        self.current_i2c_device = ""
        self.total_x = 0.0
        self.total_y = 0.0
        self.last_error_time = 0.0
        self.next_probe_time = 0.0

        self.publisher = self.create_publisher(
            String, "/optical_flow/data", 10
        )
        self.reset_service = self.create_service(
            Trigger, "/optical_flow/reset", self.reset_callback
        )

        # 每 100 ms 读取一次；未连接时也用这个定时器重试。
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("光流节点启动，等待探测 I2C 总线")

    def log_error_throttled(self, message):
        """限制错误日志频率，避免重试时刷屏。"""
        now = time.monotonic()
        if now - self.last_error_time >= 2.0:
            self.get_logger().error(message)
            self.last_error_time = now

    def read_bytes(self, fd):
        """从寄存器 0x00 开始逐字节读取 13 字节。"""
        result = wiringpi.wiringPiI2CWrite(fd, START_REGISTER)
        if result < 0:
            self.log_error_throttled(
                f"I2C 写起始寄存器失败：result={result}，仍继续读取原始字节"
            )

        data = []
        for _ in range(READ_LENGTH):
            value = wiringpi.wiringPiI2CRead(fd)
            data.append(value if value < 0 else value & 0xFF)
        return data

    def format_raw(self, data):
        """格式化完整或部分读取到的原始字节。"""
        return " ".join(
            f"{value:02X}" if 0 <= value <= 0xFF else str(value)
            for value in data
        )

    def close_i2c(self):
        """关闭当前 I2C 文件描述符并清除连接状态。"""
        if self.i2c_fd >= 0:
            try:
                os.close(self.i2c_fd)
            except OSError:
                pass
        self.i2c_fd = -1
        self.current_i2c_device = ""

    def try_open_bus(self, device):
        """打开一条候选总线并尝试读取设备；失败时返回 None。"""
        fd = -1
        try:
            fd = wiringpi.wiringPiI2CSetupInterface(device, I2C_ADDRESS)
            if fd < 0:
                return None
            data = self.read_bytes(fd)
            self.get_logger().info(
                f"{device} 原始读取：raw=[{self.format_raw(data)}]"
            )
        except Exception as error:
            # wiringPi 打开设备失败时可能抛异常，而不只是返回负数。
            self.log_error_throttled(f"{device} 打开或读取失败：{error}")
            if fd >= 0:
                os.close(fd)
            return None

        failed = [index for index, value in enumerate(data) if value < 0]
        if failed:
            self.log_error_throttled(
                f"{device} 部分读取失败：raw=[{self.format_raw(data)}]，"
                f"失败字节索引={failed}"
            )
            os.close(fd)
            return None

        if len(data) != READ_LENGTH or data[0] != EXPECTED_DEVICE_ID:
            self.log_error_throttled(
                f"{device} 设备 ID 或帧长度异常：raw=[{self.format_raw(data)}]"
            )
            os.close(fd)
            return None

        return fd, data

    def connect_device(self):
        """扫描候选总线，发现设备 ID 0x15 后保存连接。"""
        now = time.monotonic()
        if now < self.next_probe_time:
            return None
        self.next_probe_time = now + RETRY_INTERVAL_SEC

        self.get_logger().info("正在探测光流 I2C 总线")
        for device in I2C_BUS_LIST:
            # wiringPi 的 C 扩展遇到权限拒绝会直接退出进程，
            # 因此先跳过当前用户无权读写的设备文件。
            if not os.access(device, os.R_OK | os.W_OK):
                continue
            try:
                result = self.try_open_bus(device)
            except Exception as error:
                # 每条总线单独保护，确保一条设备异常不会终止整轮探测。
                self.log_error_throttled(f"探测 {device} 时出错：{error}")
                continue

            if result is None:
                continue

            self.i2c_fd, data = result
            self.current_i2c_device = device
            self.get_logger().info(f"光流设备已找到：{device}")
            return data

        self.log_error_throttled("未找到有效光流设备，稍后重新探测")
        return None

    def uint16_le(self, data, index):
        """按小端读取无符号 16 位整数。"""
        return data[index] | (data[index + 1] << 8)

    def int16_le(self, data, index):
        """按小端读取有符号 16 位整数。"""
        value = self.uint16_le(data, index)
        return value - 0x10000 if value & 0x8000 else value

    def publish_data(self, valid, tof_mm, dx_mm, dy_mm, dt_us):
        """把光流数据和累计位置发布为 String。"""
        message = String()
        message.data = (
            f"valid:{int(valid)},bus:{self.current_i2c_device},"
            f"tof_mm:{tof_mm},height_mm:{tof_mm},"
            f"dx_mm:{dx_mm:.2f},dy_mm:{dy_mm:.2f},"
            f"x_mm:{self.total_x:.2f},y_mm:{self.total_y:.2f},"
            f"dt_us:{dt_us}"
        )
        self.publisher.publish(message)

    def process_data(self, data):
        """解析一帧数据，计算本帧位移并更新累计位置。"""
        if len(data) != READ_LENGTH or data[0] != EXPECTED_DEVICE_ID:
            raise RuntimeError("数据长度或设备 ID 错误")

        tof_mm = self.uint16_le(data, 1)
        flow_x = self.int16_le(data, 5)
        flow_y = self.int16_le(data, 7)
        dt_us = self.uint16_le(data, 9)
        valid = data[11] == VALID_VALUE

        # 积分数据除以 10000 后为弧度，再乘离地高度得到位移。
        dx_mm = flow_x / 10000.0 * tof_mm
        dy_mm = flow_y / 10000.0 * tof_mm

        if valid and tof_mm > 0:
            self.total_x += dx_mm
            self.total_y += dy_mm
        else:
            dx_mm = 0.0
            dy_mm = 0.0

        self.publish_data(valid, tof_mm, dx_mm, dy_mm, dt_us)

    def timer_callback(self):
        """周期读取数据；连接中断时清理状态，下一周期重新探测。"""
        if self.i2c_fd < 0:
            data = self.connect_device()
            if data is not None:
                self.process_data(data)
            return

        try:
            data = self.read_bytes(self.i2c_fd)
            self.get_logger().info(
                f"光流原始读取：raw=[{self.format_raw(data)}]"
            )
            failed = [index for index, value in enumerate(data) if value < 0]
            if failed:
                self.log_error_throttled(
                    f"光流帧部分读取失败：raw=[{self.format_raw(data)}]，"
                    f"失败字节索引={failed}"
                )
                self.close_i2c()
                return
            if data[0] != EXPECTED_DEVICE_ID:
                self.log_error_throttled(
                    f"光流设备 ID 异常：raw=[{self.format_raw(data)}]"
                )
                self.close_i2c()
                return
            self.process_data(data)
        except Exception as error:
            self.log_error_throttled(f"光流读取异常，稍后重连：{error}")
            self.close_i2c()

    def reset_callback(self, request, response):
        """清零累计 X/Y 位移。"""
        del request
        self.total_x = 0.0
        self.total_y = 0.0
        response.success = True
        response.message = "optical flow position reset"
        self.get_logger().info("光流累计位置已清零")
        return response

    def destroy_node(self):
        """退出节点时关闭 I2C 文件描述符。"""
        self.close_i2c()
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

