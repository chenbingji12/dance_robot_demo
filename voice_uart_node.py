import rclpy
import wiringpi
from rclpy.node import Node
from std_msgs.msg import String

class VoiceUartNode(Node):
    def __init__(self):
        # 初始化节点，节点名为voice_uart_node
        super().__init__('voice_uart_node')

        # 初始化USB0，波特率115200
        wiringpi.wiringPiSetupSys()
        self.Serial = wiringpi.serialOpen('/dev/ttyUSB0',115200)
        if self.Serial<0:
            self.get_logger().error('voice_uart open failed')

        self.receive_buf=bytearray()

        # 创建发布者，发布话题为/voice/event，消息类型为String
        self.publisher = self.create_publisher(String, '/voice/event', 10)

        # 创建定时器，每20ms检查一次串口是否有数据
        self.timer = self.create_timer(0.02, self.check_uart)

        #打印串口打开成功
        self.get_logger().info('voice_uart open success')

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

    # 关闭串口
    def destroy_node(self):
        
        wiringpi.serialClose(self.Serial)
        self.get_logger().info('voice_uart close success')

        super().destroy_node()

#主函数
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

if __name__ == '__main__':
    main()