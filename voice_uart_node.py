import glob
import socket
import time

import rclpy
import wiringpi
from rclpy.node import Node
from std_msgs.msg import String


TCP_HOST = "0.0.0.0"
VOICE_TCP_PORT = 5008
SHOW_TCP_PORT = 5009
MAX_LINE_BYTES = 512

# 只扫描 USB 转串口设备，不会把摄像头 /dev/video* 当成语音串口。
VOICE_SERIAL_BY_ID = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
SERIAL_RETRY_SEC = 1.0


class VoiceUartNode(Node):
    def __init__(self):
        super().__init__("voice_uart_node")

        wiringpi.wiringPiSetupSys()
        self.serial_fd = -1
        self.serial_path = None
        self.last_serial_try_time = 0.0
        self.try_open_serial(force=True)

        self.receive_buf = bytearray()
        self.voice_tcp_receive_buf = bytearray()
        self.voice_tcp_send_buf = bytearray()
        self.show_tcp_receive_buf = bytearray()
        self.show_tcp_send_buf = bytearray()

        self.voice_tcp_server, self.voice_tcp_client = self.create_tcp_server(
            VOICE_TCP_PORT
        )
        self.show_tcp_server, self.show_tcp_client = self.create_tcp_server(
            SHOW_TCP_PORT
        )

        self.publisher = self.create_publisher(String, "/voice/event", 10)
        self.subscription = self.create_subscription(
            String, "/voice/event", self.on_voice_event, 10
        )
        self.own_publisher_gid = None
        self.timer = self.create_timer(0.02, self.check_io)
        self.get_logger().info(
            f"voice node ready; TCP listening on {VOICE_TCP_PORT} and {SHOW_TCP_PORT}"
        )

    def serial_candidates(self):
        """返回可能的语音 USB 串口路径，优先使用稳定的 by-id 路径。"""
        candidates = []
        if glob.glob(VOICE_SERIAL_BY_ID):
            candidates.append(VOICE_SERIAL_BY_ID)

        # 兼容没有创建 by-id 链接的系统；插拔后 ttyUSB 编号可能变化，
        # 因此这里只作为后备方案使用。
        for path in sorted(glob.glob("/dev/ttyUSB*")):
            if path not in candidates:
                candidates.append(path)
        return candidates

    def try_open_serial(self, force=False):
        """串口未连接时尝试打开；设备未插入时不阻塞节点启动。"""
        if self.serial_fd >= 0:
            return True

        now = time.monotonic()
        if not force and now - self.last_serial_try_time < SERIAL_RETRY_SEC:
            return False
        self.last_serial_try_time = now

        candidates = self.serial_candidates()
        if not candidates:
            self.get_logger().warning(
                "未找到语音 USB 串口，等待设备插入后自动重试"
            )
            return False

        for path in candidates:
            fd = wiringpi.serialOpen(path, 115200)
            if fd >= 0:
                self.serial_fd = fd
                self.serial_path = path
                self.get_logger().info(f"voice UART connected: {path}")
                return True

        self.get_logger().warning("找到 USB 串口但打开失败，稍后自动重试")
        return False

    def close_serial(self):
        """关闭失效串口，下一次定时器会自动重新寻找设备。"""
        if self.serial_fd >= 0:
            try:
                wiringpi.serialClose(self.serial_fd)
            except Exception as error:
                self.get_logger().warning(f"关闭语音串口失败: {error}")
        self.serial_fd = -1
        self.serial_path = None
        self.receive_buf.clear()

    def create_tcp_server(self, port):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((TCP_HOST, port))
        server.listen(1)
        server.setblocking(False)
        return server, None

    def check_io(self):
        """轮询串口和 TCP，并按换行符处理完整文本行。"""
        self.update_own_publisher_gid()
        self.try_open_serial()
        self.voice_tcp_client = self.check_tcp_accept(
            "voice", self.voice_tcp_server, self.voice_tcp_client
        )
        self.show_tcp_client = self.check_tcp_accept(
            "show", self.show_tcp_server, self.show_tcp_client
        )
        self.voice_tcp_client = self.read_tcp(
            self.voice_tcp_client,
            self.voice_tcp_receive_buf,
            self.publish_voice_event,
            "voice",
        )
        self.show_tcp_client = self.read_tcp(
            self.show_tcp_client,
            self.show_tcp_receive_buf,
            self.publish_voice_event,
            "show",
        )
        self.read_uart()
        self.flush_tcp_send(
            self.voice_tcp_client, self.voice_tcp_send_buf, "voice"
        )
        self.flush_tcp_send(self.show_tcp_client, self.show_tcp_send_buf, "show")

    def update_own_publisher_gid(self):
        if self.own_publisher_gid is not None:
            return

        for endpoint in self.get_publishers_info_by_topic("/voice/event"):
            if (
                endpoint.node_name == self.get_name()
                and endpoint.node_namespace == self.get_namespace()
            ):
                self.own_publisher_gid = bytes(endpoint.endpoint_gid)
                return

    def check_tcp_accept(self, name, server, client):
        if client is not None:
            return client
        try:
            client, address = server.accept()
            client.setblocking(False)
            self.get_logger().info(
                f"{name} TCP client connected: {address[0]}:{address[1]}"
            )
        except BlockingIOError:
            return client
        except OSError as error:
            self.get_logger().error(f"{name} TCP accept failed: {error}")
        return client

    def read_tcp(self, client, receive_buf, on_line, name):
        if client is None:
            return None

        try:
            data = client.recv(1024)
            if not data:
                self.close_tcp_client(name, client, "disconnected")
                return None
            receive_buf.extend(data)
        except BlockingIOError:
            return client
        except OSError as error:
            self.close_tcp_client(name, client, f"receive failed: {error}")
            return None

        while b"\n" in receive_buf:
            line, _, remainder = receive_buf.partition(b"\n")
            receive_buf[:] = remainder
            line = line.rstrip(b"\r")

            if len(line) > MAX_LINE_BYTES:
                self.get_logger().warning(f"忽略过长的 {name} TCP 数据")
                continue
            if line:
                on_line(line.decode("utf-8", errors="replace"))

        if len(receive_buf) > MAX_LINE_BYTES:
            receive_buf.clear()
            self.get_logger().warning(f"{name} TCP 数据超长，已清空接收缓存")
        return client

    def send_to_voice_serial(self, text):
        """把一行文本发送到语音模块；串口断开时保留 ROS/TCP 路径。"""
        if self.serial_fd < 0:
            self.get_logger().warning(f"语音串口未连接，无法发送：{text}")
            return False
        try:
            wiringpi.serialPuts(self.serial_fd, text)
            self.get_logger().info(f"voice serial TX: {text}")
            return True
        except (OSError, RuntimeError) as error:
            self.get_logger().warning(f"发送到语音串口失败: {error}")
            self.close_serial()
            return False

    def queue_tcp_broadcast(self, text):
        """把一行文本排入两个 TCP 客户端的发送缓冲。"""
        encoded = (text + "\n").encode("utf-8")
        if self.voice_tcp_client is not None:
            self.voice_tcp_send_buf.extend(encoded)
        if self.show_tcp_client is not None:
            self.show_tcp_send_buf.extend(encoded)

    def publish_voice_event(self, text, source="tcp"):
        """发布 ROS2 事件，并按来源完成串口/TCP 桥接。"""
        message = String()
        message.data = text
        self.publisher.publish(message)
        if source == "tcp":
            self.send_to_voice_serial(text)
            self.get_logger().info(f"TCP -> voice serial and /voice/event: {text}")
        elif source == "uart":
            self.queue_tcp_broadcast(text)
            self.get_logger().info(f"voice serial -> /voice/event and TCP: {text}")

    def read_uart(self):
        if self.serial_fd < 0:
            return

        try:
            available = wiringpi.serialDataAvail(self.serial_fd)
            if available < 0:
                raise OSError("serialDataAvail 返回失败")

            while available > 0:
                value = wiringpi.serialGetchar(self.serial_fd)
                if value < 0:
                    raise OSError("serialGetchar 返回失败")
                available -= 1

                if value == ord("\r"):
                    continue
                if value != ord("\n"):
                    self.receive_buf.append(value)
                    if len(self.receive_buf) > MAX_LINE_BYTES:
                        self.receive_buf.clear()
                        self.get_logger().warning("语音串口数据超长，已清空接收缓存")
                    continue

                text = self.receive_buf.decode("utf-8", errors="ignore").strip()
                self.receive_buf.clear()
                if not text:
                    continue

                self.publish_voice_event(text, source="uart")
                self.get_logger().info(f"voice_uart receive: {text}")
        except (OSError, RuntimeError) as error:
            self.get_logger().warning(f"语音串口断开: {error}，等待自动重连")
            self.close_serial()

    def on_voice_event(self, message, message_info):
        """把其它 ROS 2 节点发来的指令送给语音模块和 TCP 客户端。"""
        publisher_gid = message_info.get("publisher_gid")
        publisher_gid_data = (
            publisher_gid.get("data") if publisher_gid is not None else None
        )
        if (
            publisher_gid_data is not None
            and publisher_gid_data == self.own_publisher_gid
        ):
            return

        text = message.data.strip()
        if not text:
            return

        self.send_to_voice_serial(text)
        self.queue_tcp_broadcast(text)
        self.get_logger().info(f"/voice/event -> voice module and TCP: {text}")

    def flush_tcp_send(self, client, send_buf, name):
        if client is None or not send_buf:
            return
        try:
            sent = client.send(send_buf)
            del send_buf[:sent]
        except BlockingIOError:
            pass
        except OSError as error:
            self.close_tcp_client(name, client, f"send failed: {error}")

    def close_tcp_client(self, name, client, reason):
        if client is not None:
            client.close()
        if name == "voice":
            self.voice_tcp_client = None
            self.voice_tcp_receive_buf.clear()
            self.voice_tcp_send_buf.clear()
        else:
            self.show_tcp_client = None
            self.show_tcp_receive_buf.clear()
            self.show_tcp_send_buf.clear()
        self.get_logger().info(f"{name} TCP client {reason}")

    def destroy_node(self):
        self.close_serial()
        self.close_tcp_client("voice", self.voice_tcp_client, "closed")
        self.close_tcp_client("show", self.show_tcp_client, "closed")
        self.voice_tcp_server.close()
        self.show_tcp_server.close()
        self.get_logger().info("voice_uart closed")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VoiceUartNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
