import os
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


# 播放脚本也必须使用队友的虚拟环境。
PYTHON = "/home/orangepi/Desktop/competition/.venv/bin/python"
SCRIPT = "/home/orangepi/Desktop/competition/play_music.py"


class MusicPlayerNode(Node):
    """接收歌曲文件名，并让虚拟环境中的脚本播放歌曲。"""

    def __init__(self):
        super().__init__("music_player_node")

        # 收到歌曲名后开始播放，例如：盛唐游.wav。
        self.play_subscription = self.create_subscription(
            String, "/music/play", self.play_callback, 10
        )

        # 告诉节拍节点和 ShowManagerNode 播放是否开始或结束。
        self.status_publisher = self.create_publisher(
            String, "/music/play_status", 10
        )

        # true 表示停止当前播放。
        self.stop_service = self.create_service(
            SetBool, "/music/stop", self.stop_callback
        )

        self.process = None
        self.lock = threading.Lock()
        self.get_logger().info("music_player_node started")

    def play_callback(self, message):
        """处理 /music/play 话题中的歌曲名。"""
        song = message.data.strip()
        if not song:
            self.get_logger().warning("收到空歌曲名，忽略播放请求")
            return

        # 一次只允许播放一首歌曲，避免多个播放进程同时占用声卡。
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                self.get_logger().warning("已有歌曲正在播放，忽略新的播放请求")
                return

            try:
                self.start_playing(song)
            except Exception as error:
                self.get_logger().error(f"播放启动失败：{error}")

    def start_playing(self, song):
        """启动播放脚本。调用本函数时已经持有 lock。"""
        if not os.path.isfile(PYTHON):
            raise FileNotFoundError(PYTHON)
        if not os.path.isfile(SCRIPT):
            raise FileNotFoundError(SCRIPT)

        environment = os.environ.copy()
        environment["PYTHONUNBUFFERED"] = "1"
        environment["XDG_RUNTIME_DIR"] = "/run/user/1000"
        environment["PULSE_SERVER"] = "unix:/run/user/1000/pulse/native"

        # 播放脚本是独立进程，ROS2 节点仍能同时处理其它消息。
        self.process = subprocess.Popen(
            [PYTHON, SCRIPT, song],
            cwd=os.path.dirname(SCRIPT),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=environment,
        )

        self.status_publisher.publish(String(data=f"play_started:{song}"))

        # 单独线程读取输出，避免播放脚本输出过多而阻塞子进程。
        process = self.process
        threading.Thread(
            target=self.read_output, args=(process,), daemon=True
        ).start()

    def read_output(self, process):
        """读取播放脚本日志，并在进程结束后发布结束状态。"""
        if process.stdout is not None:
            for line in process.stdout:
                line = line.strip()
                if line:
                    self.get_logger().info(f"[player] {line}")
            process.stdout.close()

        return_code = process.wait()
        with self.lock:
            if self.process is process:
                self.process = None

        self.status_publisher.publish(
            String(data=f"play_finished:{return_code}")
        )

    def stop_callback(self, request, response):
        """处理 /music/stop 服务请求。"""
        if not request.data:
            response.success = True
            response.message = "no action"
            return response

        self.stop_process()
        response.success = True
        response.message = "player stopped"
        return response

    def stop_process(self):
        """停止播放：先正常结束，超时后强制结束。"""
        with self.lock:
            process = self.process

        if process is None or process.poll() is not None:
            return

        process.terminate()
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

        with self.lock:
            if self.process is process:
                self.process = None

    def destroy_node(self):
        """节点退出前停止播放。"""
        self.stop_process()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MusicPlayerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
