import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from dance_robot_interfaces.action import ExecuteDance


class DanceActionClient(Node):
    def __init__(self):
        super().__init__('dance_action_client')

        # 连接到 /dance/execute Action Server
        self.client = ActionClient(
            self,
            ExecuteDance,
            '/dance/execute'
        )

        self.done = False

    def send_goal(self, dance_name, duration):
        # 创建 Goal 消息
        goal = ExecuteDance.Goal()
        goal.dance_name = dance_name
        goal.duration = duration

        # 等待 Action Server 出现
        if not self.client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('找不到 Action Server')
            self.done = True
            return

        # 异步发送 Goal，并注册反馈回调
        future = self.client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        # Goal 是否被接受，由这个回调处理
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        # future.result() 是服务端对 Goal 的回应
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warning('Goal 被拒绝')
            self.done = True
            return

        self.get_logger().info('Goal 已接受')

        # 请求最终 Result
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_message):
        # feedback_message.feedback 才是真正的反馈内容
        feedback = feedback_message.feedback

        self.get_logger().info(
            f'进度: {feedback.progress}%'
            f'，步骤: {feedback.current_step}'
        )

    def result_callback(self, future):
        # 取出最终结果
        result = future.result().result

        self.get_logger().info(
            f'执行完成: success={result.success}'
            f'，message={result.message}'
        )

        self.done = True


def main():
    rclpy.init()

    node = DanceActionClient()
    node.send_goal('wave', 5)

    # 只运行到收到最终结果为止
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()