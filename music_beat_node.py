import os
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# 节拍分析脚本必须使用队友的虚拟环境。
PYTHON = "/home/orangepi/Desktop/competition/.venv/bin/python"
SCRIPT = "/home/orangepi/Desktop/competition/bpm_analyze.py"


class MusicBeatNode(Node):
    """分析歌曲节拍，并在歌曲真正开始播放后按时间发布节拍。"""

    def __init__(self):
        super().__init__("music_beat_node")

        # ShowManagerNode 发布歌曲名，触发 bpm_analyze.py。
        self.start_subscription = self.create_subscription(
            String, "/music/beat_start", self.start_callback, 10
        )

        # 播放节点发布 play_started:歌曲名，作为节拍计时起点。
        self.play_subscription = self.create_subscription(
            String, "/music/play_status", self.play_status_callback, 10
        )

        # 每个节拍发布一条消息，例如 BEAT:1250。
        self.beat_publisher = self.create_publisher(String, "/music/beat", 10)

        # 发布分析开始、分析完成和节拍完成等状态。
        self.status_publisher = self.create_publisher(
            String, "/music/beat_status", 10
        )

        # 5 ms 检查一次是否到了下一个节拍时间。
        self.timer = self.create_timer(0.005, self.publish_due_beats)

        # 下面这些变量描述节拍流程的当前状态。
        self.process = None       # 正在运行的 bpm_analyze.py
        self.song = None          # 当前分析的歌曲
        self.beats = []           # 分析得到的节拍时间戳，单位为毫秒
        self.play_pending = False # 播放已开始，但节拍还没有分析完
        self.schedule_start = None # 播放开始的单调时钟时间
        self.next_index = 0       # 下一个要发布的节拍在 beats 中的下标
        self.lock = threading.Lock()

        self.get_logger().info("music_beat_node started")

    def start_callback(self, message):
        """收到歌曲名后启动节拍分析。"""
        song = message.data.strip()
        if not song:
            self.get_logger().warning("收到空歌曲名，忽略节拍分析请求")
            return

        with self.lock:
            # 防止同一时间启动两个节拍分析程序。
            if self.process is not None and self.process.poll() is None:
                self.get_logger().warning("已有节拍分析正在运行，忽略新的请求")
                return

            # 开始新歌曲前清空上一首歌曲的节拍状态。
            self.song = song
            self.beats = []
            self.play_pending = False
            self.schedule_start = None
            self.next_index = 0

            try:
                self.start_analysis(song)
            except Exception as error:
                self.get_logger().error(f"节拍分析启动失败：{error}")

    def start_analysis(self, song):
        """启动 bpm_analyze.py。调用本函数时已经持有 lock。"""
        if not os.path.isfile(PYTHON):
            raise FileNotFoundError(PYTHON)
        if not os.path.isfile(SCRIPT):
            raise FileNotFoundError(SCRIPT)

        environment = os.environ.copy()
        environment["PYTHONUNBUFFERED"] = "1"

        self.process = subprocess.Popen(
            [PYTHON, SCRIPT, song],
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
        threading.Thread(
            target=self.read_stdout, args=(process, song), daemon=True
        ).start()
        threading.Thread(
            target=self.read_stderr, args=(process,), daemon=True
        ).start()

        self.publish_status(f"analysis_started:{song}")

    def read_stdout(self, process, song):
        """读取节拍分析协议，把节拍时间戳保存到 beats。"""
        if process.stdout is None:
            return

        for line in process.stdout:
            line = line.strip()

            if line.startswith("BPM:"):
                # BPM 是状态信息，不是具体节拍，直接转发即可。
                self.publish_status(line)

            elif line.startswith("BEAT:"):
                # 协议格式：BEAT:毫秒时间戳。
                try:
                    beat_ms = int(line.split(":", 1)[1])
                except ValueError:
                    self.get_logger().warning(f"无法解析节拍：{line}")
                    continue

                with self.lock:
                    self.beats.append(beat_ms)

            elif line.startswith("BEAT_ANALYSIS_FINISHED:"):
                self.publish_status(f"analysis_ready:{song}")

        process.stdout.close()
        return_code = process.wait()

        with self.lock:
            if self.process is process:
                self.process = None

        self.publish_status(f"analysis_finished:{return_code}")

    def read_stderr(self, process):
        """读取分析脚本的普通日志，并显示在 ROS2 日志中。"""
        if process.stderr is None:
            return

        for line in process.stderr:
            line = line.strip()
            if line:
                self.get_logger().info(f"[bpm] {line}")

        process.stderr.close()

    def play_status_callback(self, message):
        """收到播放开始状态后，准备节拍计时。"""
        if not message.data.startswith("play_started:"):
            return

        started_song = message.data.split(":", 1)[1]

        with self.lock:
            # 只响应当前正在分析的歌曲，避免串台。
            if self.song != started_song:
                return

            if self.beats:
                self.schedule_start = time.monotonic()
                self.next_index = 0
                self.play_pending = False
            else:
                # 分析还没有结束，等第一个节拍读入后再开始计时。
                self.play_pending = True

    def publish_due_beats(self):
        """由 ROS2 定时器调用，发布已经到时间的节拍。"""
        with self.lock:
            # 播放先开始、分析后完成时，在这里补上计时起点。
            if self.schedule_start is None and self.play_pending and self.beats:
                self.schedule_start = time.monotonic()
                self.next_index = 0
                self.play_pending = False

            if self.schedule_start is None:
                return

            elapsed_ms = (time.monotonic() - self.schedule_start) * 1000.0

            # 一次定时器回调可能跨过多个节拍，所以使用 while 追赶所有到期节拍。
            while (
                self.next_index < len(self.beats)
                and self.beats[self.next_index] <= elapsed_ms
            ):
                beat_ms = self.beats[self.next_index]
                self.beat_publisher.publish(String(data=f"BEAT:{beat_ms}"))
                self.next_index += 1

            if self.next_index >= len(self.beats):
                self.status_publisher.publish(String(data="beats_finished"))
                self.schedule_start = None

    def destroy_node(self):
        """节点退出前停止节拍分析程序。"""
        with self.lock:
            process = self.process

        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

        return super().destroy_node()

    def publish_status(self, status):
        """发布节拍分析状态。"""
        self.status_publisher.publish(String(data=status))


def main(args=None):
    rclpy.init(args=args)
    node = MusicBeatNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
