import wiringpi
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

        #创建发布者，发布话题为/stm32/command_receive，消息类型为String
        self.publisher = self.create_publisher(String, '/stm32/command_receive', 10)
        
        #创建接收者，接收话题为/stm32/command_publish，消息类型为String
        self.subscriber = self.create_subscription(String, '/stm32/command_publish', self.callback, 10)

        #创建定时器，每5ms检查一次串口是否有数据
        self.timer = self.create_timer(0.005, self.check_uart)

        self.get_logger().info('stm32_uart open success')

    # 检查串口是否有数据
    def check_uart(self):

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
                        f'voice_uart receive: {text}'
                    )

                self.receive_buf.clear()

    #将topic接收到的命令发送到stm32串口
    def callback(self, message):

        #去掉命令中的空格和换行符
        command=message.data.strip()

        wiringpi.serialPuts(self.Serial, command)

        self.get_logger().info(f'stm32_uart send: {command}')

    # 关闭串口
    def close_uart(self):
        
        wiringpi.serialClose(self.Serial)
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