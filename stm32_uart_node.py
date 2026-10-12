import wiringpi
import socket
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class Stm32UartNode(Node):
    def __init__(self):
        super().__init__('stm32_uart_node')

        # 初始化串口7，波特率115200
        wiringpi.wiringPiSetupSys()
        self.Serial = wiringpi.serialOpen('/dev/ttyS7',115200)
        if self.Serial<0:
            self.get_logger().error('stm32_uart open failed')

        self.receive_buf=bytearray()

        # 创建只读 TCP 调试服务，UART7 数据发送给连接的客户端
        self.tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.tcp_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.tcp_server.bind(('', 5007))
        self.tcp_server.listen(1)
        self.tcp_server.setblocking(False)
        self.tcp_client = None

        #创建发布者，发布话题为/stm32/command_receive，消息类型为String
        self.publisher = self.create_publisher(String, '/stm32/command_receive', 10)
        
        #创建接收者，接收话题为/stm32/command_publish，消息类型为String
        # 队列要足够深：节拍数组是连续快发几十条，队列太浅会被丢弃。
        self.subscriber = self.create_subscription(String, '/stm32/command_publish', self.callback, 200)

        # 手柄状态也通过这个节点发送，避免另一个进程同时打开 UART7。
        self.xbox_subscriber = self.create_subscription(
            String, '/xbox/state', self.xbox_callback, 1
        )

        #创建定时器，每5ms检查一次串口是否有数据
        self.timer = self.create_timer(0.005, self.check_uart)

        self.get_logger().info('stm32_uart open success')

    # 检查串口是否有数据
    def check_uart(self):
        self.check_tcp()

        #检查串口是否有数据等待
        while wiringpi.serialDataAvail(self.Serial) > 0:

            value = wiringpi.serialGetchar(self.Serial)
            if value == ord('\r'):
                continue

            if value != ord('\n'):
                self.receive_buf.append(value)
            else:
                text = self.receive_buf.decode('utf-8',errors='ignore').strip()

                if text:
                    message = String()
                    message.data = text
                    self.publisher.publish(message)
                    self.get_logger().info(
                        f'stm32_uart receive: {text}'
                    )
                    self.send_tcp_line(text)

                self.receive_buf.clear()

    def check_tcp(self):
        """接受一个 TCP 客户端，并将收到的字节原样转发到 UART7。"""
        if self.tcp_client is None:
            try:
                client, address = self.tcp_server.accept()
                client.setblocking(False)
                self.tcp_client = client
                self.get_logger().info(
                    f'TCP monitor connected: {address[0]}:{address[1]}'
                )
            except BlockingIOError:
                return

        try:
            data = self.tcp_client.recv(4096)
            if data == b'':
                self.tcp_client.close()
                self.tcp_client = None
                self.get_logger().info('TCP monitor disconnected')
            elif data:
                if self.Serial < 0:
                    self.get_logger().warning(
                        f"TCP data discarded because STM32 UART is unavailable: {data!r}"
                    )
                else:
                    try:
                        for value in data:
                            wiringpi.serialPutchar(self.Serial, value)
                        self.get_logger().info(
                            f"TCP -> STM32 UART7: {data!r}"
                        )
                    except (OSError, RuntimeError) as error:
                        self.get_logger().warning(
                            f"TCP data to STM32 UART failed: {error}"
                        )
        except BlockingIOError:
            pass
        except OSError as error:
            self.get_logger().warning(f'TCP monitor closed: {error}')
            self.tcp_client.close()
            self.tcp_client = None

    def send_tcp_line(self, text):
        """将 UART7 完整状态行发送给 TCP 客户端，不写回 UART7。"""
        if self.tcp_client is None:
            return

        try:
            self.tcp_client.sendall((text + '\n').encode('utf-8'))
        except OSError as error:
            self.get_logger().warning(f'TCP monitor send failed: {error}')
            self.tcp_client.close()
            self.tcp_client = None

    #将topic接收到的命令发送到stm32串口
    def callback(self, message):

        #去掉命令中的空格和换行符
        command=message.data.strip()

        wiringpi.serialPuts(self.Serial, command)

        self.get_logger().info(f'stm32_uart send: {command}')

    def xbox_callback(self, message):
        """将 Xbox 手柄协议帧从 UART7 转发给 STM32。"""
        if self.Serial < 0:
            return

        frame = message.data.strip()
        if not frame.startswith('LX:') or len(frame) > 128:
            self.get_logger().warning('忽略格式错误的 Xbox 手柄帧')
            return

        # STM32 使用串口空闲中断分帧，行尾换行也保留，便于调试查看。
        wiringpi.serialPuts(self.Serial, frame + '\n')

    # 关闭串口
    def close_uart(self):
        
        wiringpi.serialClose(self.Serial)
        if self.tcp_client is not None:
            self.tcp_client.close()
            self.tcp_client = None
        self.tcp_server.close()
        self.get_logger().info('stm32_uart close success')

        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Stm32UartNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_uart()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
