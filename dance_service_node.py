"""舞蹈模式 Service 示例。

Service 适合“一次请求、一次响应”的操作。
这里使用 SetBool：

- 请求 request.data=True：启用舞蹈模式；
- 请求 request.data=False：停用舞蹈模式；
- response 返回是否处理成功以及文字说明。
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetBool


class DanceServiceNode(Node):
    """提供 /dance/enable 服务的节点。"""

    def __init__(self):
        # 初始化节点名称。
        super().__init__('dance_service_node')

        # 保存当前舞蹈模式状态。
        self.dance_enabled = False

        # 创建 Service。
        #
        # SetBool：服务接口类型，内部包含 bool 请求和响应字段。
        # /dance/enable：服务名称。
        # self.handle_enable：收到请求时调用的回调。
        self.service = self.create_service(
            SetBool,
            '/dance/enable',
            self.handle_enable
        )

        self.get_logger().info('舞蹈服务已启动，等待请求')

    def handle_enable(self, request, response):
        """处理启用或停用舞蹈模式的请求。"""

        # request.data 是客户端发送的 True 或 False。
        self.dance_enabled = request.data

        if self.dance_enabled:
            # 填写响应对象，然后返回给客户端。
            response.success = True
            response.message = '舞蹈模式已启用'
            self.get_logger().info('收到请求：启用舞蹈模式')
        else:
            response.success = True
            response.message = '舞蹈模式已停用'
            self.get_logger().info('收到请求：停用舞蹈模式')

        # 返回 response 后，ROS2 会把结果发送回调用方。
        return response


def main(args=None):
    """ROS2 Python 节点的标准启动函数。"""

    # 初始化 ROS2。
    rclpy.init(args=args)

    # 创建 Service 节点。
    node = DanceServiceNode()

    try:
        # 持续等待 Service 请求。
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Ctrl+C 时正常退出。
        pass

    # 释放节点和 ROS2 资源。
    node.destroy_node()
    rclpy.shutdown()


# 直接运行此文件时启动节点。
if __name__ == '__main__':
    main()
