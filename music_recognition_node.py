import os
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


# 队友的程序必须使用这个虚拟环境运行。
PYTHON = "/home/orangepi/Desktop/competition/.venv/bin/python"
SCRIPT = "/home/orangepi/Desktop/competition/music_recognize.py"


class MusicRecognitionNode(Node):
    """通过 ROS2 服务启动音乐识别程序，并发布识别结果。"""

    def __init__(self):
        super().__init__("music_recognition_node")

        # 识别到歌曲后发布歌曲名，ShowManagerNode 可以订阅这个话题。
        self.recognized_publisher = self.create_publisher(
            String, "/music/recognized", 10
        )

        # 发布识别过程中的状态，例如 MUSIC_PLAY_STARTED:xxx。
        self.status_publisher = self.create_publisher(
            String, "/music/status", 10
        )

        # true 表示开始识别，false 表示停止识别。
        self.service = self.create_service(
            SetBool, "/music/recognize", self.recognize_callback
        )

        # 保存当前正在运行的外部程序。
        self.process = None

        # ROS2 回调和输出线程可能同时访问 process，所以需要锁。
        self.lock = threading.Lock()

        self.get_logger().info("music_recognition_node started")

    def recognize_callback(self, request, response):
        """处理 /music/recognize 服务请求。"""
        if request.data:
            # 启动识别程序前先检查是否已经有一个识别程序在运行。
            with self.lock:
                if self.process is not None and self.process.poll() is None:
                    response.success = True
                    response.message = "recognition already running"
                    return response

                try:
                    self.start_recognition()
                except Exception as error:
                    response.success = False
                    response.message = f"recognition start failed: {error}"
                    self.get_logger().error(response.message)
                    return response

            response.success = True
            response.message = "recognition started"
            return response

        # false 请求表示停止识别。
        self.stop_process()
        response.success = True
        response.message = "recognition stopped"
        return response

    def start_recognition(self):
        """启动队友的音乐识别脚本。调用本函数时已经持有 lock。"""
        if not os.path.isfile(PYTHON):
            raise FileNotFoundError(PYTHON)
        if not os.path.isfile(SCRIPT):
            raise FileNotFoundError(SCRIPT)

        # 复制当前环境，再补充远程桌面音频所需的环境变量。
        environment = os.environ.copy()
        environment["PYTHONUNBUFFERED"] = "1"
        environment["XDG_RUNTIME_DIR"] = "/run/user/1000"
        environment["PULSE_SERVER"] = "unix:/run/user/1000/pulse/native"

        # stdout 是正式协议，stderr 是普通日志，两者分开读取。
        self.process = subprocess.Popen(
            [PYTHON, SCRIPT],
            cwd=os.path.dirname(SCRIPT),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=environment,
        )

        process = self.process

        # 不能在 ROS2 主线程中阻塞读取 stdout，否则节点无法继续处理服务和话题。
        threading.Thread(
            target=self.read_stdout, args=(process,), daemon=True
        ).start()
        threading.Thread(
            target=self.read_stderr, args=(process,), daemon=True
        ).start()

        self.publish_status("recognition_started")

    def read_stdout(self, process):
        """读取脚本的正式协议，并转换成 ROS2 消息。"""
        if process.stdout is None:
            return

        for line in process.stdout:
            line = line.strip()

            if line.startswith("MUSIC_RECOGNIZED:"):
                # 协议格式：MUSIC_RECOGNIZED:歌曲名:BPM。
                parts = line.split(":", 2)
                if len(parts) >= 2:
                    song = parts[1]
                    self.recognized_publisher.publish(String(data=song))
                    self.publish_status(line)
                    self.get_logger().info(f"识别到歌曲：{song}")

            elif line.startswith(
                ("MUSIC_PLAY_STARTED:", "MUSIC_FINISHED:", "MUSIC_ERROR:")
            ):
                self.publish_status(line)

        process.stdout.close()
        self.wait_for_process(process)

    def read_stderr(self, process):
        """读取脚本的普通日志，转发到 ROS2 日志，不发布到业务话题。"""
        if process.stderr is None:
            return

        for line in process.stderr:
            line = line.strip()
            if line:
                self.get_logger().info(f"[music_recognize] {line}")

        process.stderr.close()

    def wait_for_process(self, process):
        """等待外部程序结束，并清理 process 引用。"""
        return_code = process.wait()
        with self.lock:
            if self.process is process:
                self.process = None
        self.get_logger().info(f"音乐识别程序退出，返回码：{return_code}")

    def publish_status(self, status):
        """把识别过程状态发布给其它 ROS2 节点。"""
        self.status_publisher.publish(String(data=status))

    def stop_process(self):
        """停止识别程序；正常停止失败时再强制结束。"""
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
        """节点退出前关闭外部识别程序。"""
        self.stop_process()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MusicRecognitionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
