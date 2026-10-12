import os
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


# 播放脚本也必须使用队友的虚拟环境。
PYTHON = "/home/orangepi/Desktop/competition/.venv/bin/python"
SCRIPT = "/home/orangepi/Desktop/competition/play_music.py"

# 等待节拍数组上传完成的超时时间，超过则放弃本次播放。
BEAT_UPLOAD_TIMEOUT_SEC = 30.0
# 播放脚本打印这一行，表示音频已经加载完毕、只等发令。
READY_TOKEN = "READY"


class MusicPlayerNode(Node):
    """接收歌曲名，预加载音频，等节拍上传完成后与 beat_start 同时出声。"""

    def __init__(self):
        super().__init__("music_player_node")

        # 收到歌曲名后开始播放，例如绝对路径 /.../pure_music/盛唐游.wav。
        self.play_subscription = self.create_subscription(
            String, "/music/play", self.play_callback, 10
        )

        # 告诉节拍节点和 ShowManagerNode 播放所处阶段。
        self.status_publisher = self.create_publisher(
            String, "/music/play_status", 10
        )

        # 节拍节点上传完节拍数组后会在这个话题上回报结果。
        self.status_subscription = self.create_subscription(
            String, "/music/play_status", self.play_status_callback, 10
        )

        # 请求节拍节点上传节拍数组。
        self.play_request_publisher = self.create_publisher(
            String, "/music/play_request", 10
        )

        # beat_start 是 STM32 的节拍计时起点，必须与真正出声同一瞬间发出。
        self.stm32_publisher = self.create_publisher(
            String, "/stm32/command_publish", 10
        )

        # true 表示停止当前播放。
        self.stop_service = self.create_service(
            SetBool, "/music/stop", self.stop_callback
        )

        # 检查节拍上传是否超时。
        self.wait_timer = self.create_timer(0.1, self.check_preload_timeout)

        self.process = None
        self.current_song = None
        self.preload_start = None
        self.preload_ready = False
        self.audio_ready = False
        self.beat_ready = False
        self.beats_uploaded = False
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
        """启动播放脚本预加载。调用本函数时已经持有 lock。"""
        if not os.path.isfile(PYTHON):
            raise FileNotFoundError(PYTHON)
        if not os.path.isfile(SCRIPT):
            raise FileNotFoundError(SCRIPT)

        environment = os.environ.copy()
        environment["PYTHONUNBUFFERED"] = "1"
        environment["XDG_RUNTIME_DIR"] = "/run/user/1000"
        environment["PULSE_SERVER"] = "unix:/run/user/1000/pulse/native"

        # stdin 用于向播放脚本发 "go" 放行，所以必须是管道。
        self.process = subprocess.Popen(
            [PYTHON, SCRIPT, song],
            cwd=os.path.dirname(SCRIPT),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=environment,
        )

        self.current_song = song
        self.preload_start = time.monotonic()
        self.preload_ready = False
        self.audio_ready = False
        self.beat_ready = False
        self.beats_uploaded = False

        # 先让节拍节点把节拍数组上传给 STM32。
        self.play_request_publisher.publish(String(data=f"preload:{song}"))

        # 单独线程读取输出，避免播放脚本输出过多而阻塞子进程。
        process = self.process
        threading.Thread(
            target=self.read_output, args=(process,), daemon=True
        ).start()

        self.status_publisher.publish(String(data=f"preloading:{song}"))
        self.get_logger().info(f"开始预加载：{song}")

    def read_output(self, process):
        """读取播放脚本日志，识别 READY 与节拍上传完成两种放行条件。"""
        if process.stdout is not None:
            for line in process.stdout:
                line = line.strip()
                if not line:
                    continue

                self.get_logger().info(f"[player] {line}")

                if line == READY_TOKEN:
                    with self.lock:
                        self.audio_ready = True
                    self.try_send_go()

        process.stdout.close()
        return_code = process.wait()
        with self.lock:
            if self.process is process:
                self.process = None

        self.status_publisher.publish(
            String(data=f"play_finished:{return_code}")
        )

    def play_status_callback(self, message):
        """监听节拍节点的上传结果，两个条件都满足时发令出声。"""
        status = message.data.strip()

        if status.startswith("beats_uploaded:"):
            with self.lock:
                self.beats_uploaded = True
                self.beat_ready = True
            self.try_send_go()
            return

        if status == "beats_upload_failed":
            self.abort_play("节拍数组上传失败")
            return

    def try_send_go(self):
        """音频已加载且节拍已上传时，同时发 go 与 beat_start。"""
        with self.lock:
            if not (self.audio_ready and self.beat_ready):
                return
            if self.preload_ready:
                return
            process = self.process
            song = self.current_song
            if process is None or process.poll() is not None:
                return
            if process.stdin is None:
                return

            # 先标记已放行，避免两条异步路径重复发令。
            self.preload_ready = True

        # 顺序在这里很关键：让脚本出声与 STM32 开始计时必须紧邻。
        self.stm32_publisher.publish(String(data="beat_start"))
        try:
            process.stdin.write("go\n")
            process.stdin.flush()
        except (OSError, ValueError) as error:
            self.get_logger().error(f"发送 go 失败：{error}")
            return

        self.status_publisher.publish(String(data=f"play_started:{song}"))
        self.get_logger().info(f"已发令出声：{song}")

    def check_preload_timeout(self):
        """预加载或节拍上传长时间没有结果时放弃本次播放。"""
        with self.lock:
            start = self.preload_start
            done = self.preload_ready
            process = self.process

        if start is None or done:
            return
        if process is None or process.poll() is not None:
            return
        if time.monotonic() - start > BEAT_UPLOAD_TIMEOUT_SEC:
            self.abort_play("等待节拍上传超时")

    def abort_play(self, reason):
        """放弃本次播放：停子进程、上报失败，不发 beat_start。"""
        self.get_logger().error(f"放弃播放：{reason}")
        self.stop_process()
        with self.lock:
            self.preload_start = None
            self.preload_ready = False
        self.status_publisher.publish(String(data=f"play_failed:{reason}"))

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
        """停止播放：先关闭 stdin，再正常结束，超时后强制结束。"""
        with self.lock:
            process = self.process

        if process is None or process.poll() is not None:
            return

        # 关闭 stdin 让还在等待发令的脚本直接退出，不出声。
        if process.stdin is not None:
            try:
                process.stdin.close()
            except OSError:
                pass

        process.terminate()
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

        with self.lock:
            if self.process is process:
                self.process = None
            self.preload_start = None
            self.preload_ready = False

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