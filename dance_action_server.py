"""舞蹈 Action Server 示例。

Action 适合执行时间较长、需要反馈进度、允许取消的任务。
本节点模拟执行一段舞蹈：

- Goal：舞蹈名称和持续时间；
- Feedback：当前进度和当前步骤；
- Result：是否成功以及最终说明。

当前节点只模拟执行，不发送 UART，也不控制真实舵机。
后续可以在 execute_callback() 中加入 UART 指令发送。
"""

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from dance_robot_interfaces.action import ExecuteDance


class DanceActionServer(Node):
    """提供 /dance/execute Action 的服务端节点。"""

    def __init__(self):
        # 初始化节点名称。
        super().__init__('dance_action_server')

        # 创建 Action Server。
        #
        # ExecuteDance：自定义 Action 接口，定义 Goal、Result、Feedback。
        # dance/execute：Action 名称，客户端必须使用同一个名称。
        # execute_callback：真正执行任务的回调。
        # goal_callback：收到新 Goal 时，决定接受还是拒绝。
        # cancel_callback：收到取消请求时，决定接受还是拒绝。
        # ReentrantCallbackGroup：允许多个回调在合适时机并发执行。
        self._action_server = ActionServer(
            self,
            ExecuteDance,
            'dance/execute',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )

        self.get_logger().info('Action server is ready: /dance/execute')

    def goal_callback(self, goal_request):
        """检查客户端发来的 Goal 是否有效。"""

        # 舞蹈名称为空时拒绝任务。
        if not goal_request.dance_name.strip():
            self.get_logger().warning('Rejecting goal: dance_name is empty')
            return GoalResponse.REJECT

        # 限制持续时间，避免测试时传入无效或过大的数值。
        if goal_request.duration < 1 or goal_request.duration > 60:
            self.get_logger().warning('Rejecting goal: duration must be 1..60 seconds')
            return GoalResponse.REJECT

        # 所有检查通过，接受 Goal。
        self.get_logger().info(
            f'Accepting goal: {goal_request.dance_name}, '
            f'{goal_request.duration} seconds'
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """决定是否接受客户端发来的取消请求。"""

        # 当前示例无额外条件，直接允许取消。
        self.get_logger().info('Accepting cancel request')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """执行一段模拟舞蹈，并持续发布 Feedback。"""

        # 从已接受的 Goal 中读取任务参数。
        duration = goal_handle.request.duration
        dance_name = goal_handle.request.dance_name

        # 创建 Feedback 消息对象，循环中反复更新它。
        feedback = ExecuteDance.Feedback()

        # 每循环一次，模拟执行一秒钟的舞蹈动作。
        for second in range(duration):
            # Action 执行期间，客户端可能发来取消请求。
            if goal_handle.is_cancel_requested:
                # 先把 Goal 标记为 canceled，再返回失败结果。
                goal_handle.canceled()
                result = ExecuteDance.Result()
                result.success = False
                result.message = 'dance cancelled'
                self.get_logger().info('Dance cancelled')
                return result

            # 根据已经执行的秒数计算百分比进度。
            feedback.progress = int(second * 100 / duration)

            # 记录当前执行到哪一个步骤。
            feedback.current_step = f'{dance_name}: step {second + 1}/{duration}'

            # 把当前 Feedback 发给 Action Client。
            goal_handle.publish_feedback(feedback)

            # 终端和 rqt_console 都可以看到这条日志。
            self.get_logger().info(
                f'Progress: {feedback.progress}% - {feedback.current_step}'
            )

            # 这里只是模拟动作耗时，真实系统应替换为动作调度或 UART 控制。
            time.sleep(1)

        # 循环结束，补发 100% 的最终 Feedback。
        feedback.progress = 100
        feedback.current_step = f'{dance_name}: finished'
        goal_handle.publish_feedback(feedback)

        # 标记 Goal 成功完成。
        goal_handle.succeed()

        # 构造最终 Result 并返回给客户端。
        result = ExecuteDance.Result()
        result.success = True
        result.message = f'{dance_name} finished'
        self.get_logger().info(result.message)
        return result


def main(args=None):
    """ROS2 Python Action Server 的标准启动函数。"""

    # 初始化 ROS2。
    rclpy.init(args=args)

    # 创建 Action Server 节点。
    node = DanceActionServer()

    # 使用多线程执行器，便于执行任务时仍能处理其他回调，
    # 例如取消请求或其他 ROS2 通信。
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        # 持续处理 Action、日志和其他回调。
        executor.spin()
    except KeyboardInterrupt:
        # Ctrl+C 时离开循环，进入清理流程。
        pass
    finally:
        # 按顺序停止执行器、销毁节点、关闭 ROS2。
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()