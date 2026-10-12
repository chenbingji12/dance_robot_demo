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

# 节拍数组上传参数。STM32 的 Receive_Bmp 每行解析 10 个逗号分隔整数，
# 行间留出间隔，避免 UART 空闲中断把多行合并成一帧。
BEATS_PER_LINE = 10
# 行间留足时间：115200 波特率下一行约 66 字节需要约 6ms 发完，
# 再加上 stm32_uart_node 的订阅队列深度只有 10，
# 间隔太短会让 ROS2 队列溢出，导致 STM32 收不到全部节拍。
BEAT_UPLOAD_INTERVAL_SEC = 0.02
# STM32 的 Beat_Start 要求至少 2 个时间戳，否则拒绝启动。
MIN_BEATS_FOR_PLAY = 2


class MusicBeatNode(Node):
    """分析歌曲节拍，并把节拍数组一次性上传给 STM32。"""

    def __init__(self):
        super().__init__("music_beat_node")

        # ShowManagerNode 发布歌曲名，触发 bpm_analyze.py。
        self.start_subscription = self.create_subscription(
            String, "/music/beat_start", self.start_callback, 10
        )

        # 播放节点发布 play_started:歌曲名，表示真正出声的时刻。
        self.play_subscription = self.create_subscription(
            String, "/music/play_status", self.play_status_callback, 10
        )

        # 播放节点请求预加载，收到后立刻把节拍数组上传给 STM32。
        self.play_request_subscription = self.create_subscription(
            String, "/music/play_request", self.play_request_callback, 10
        )

        # 每个节拍发布一条消息，例如 BEAT:1250。只用于调试观察。
        self.beat_publisher = self.create_publisher(String, "/music/beat", 10)

        # 发布分析开始、分析完成、节拍上传结果等状态。
        self.status_publisher = self.create_publisher(
            String, "/music/beat_status", 10
        )

        # 节拍上传结果还要告诉播放节点，
        # 因为播放节点需要在上传完成的瞬间才能发令出声。
        self.play_status_publisher = self.create_publisher(
            String, "/music/play_status", 10
        )

        # ShowManagerNode 监听 /music/status，节拍分析完成后
        # 要在这个话题上告诉它可以请求播放了。
        self.show_status_publisher = self.create_publisher(
            String, "/music/status", 10
        )

        # 上传节拍数组时直接发到 STM32 串口话题。
        self.stm32_publisher = self.create_publisher(
            String, "/stm32/command_publish", 10
        )

        # 5 ms 检查一次是否到了下一个节拍时间（仅调试输出）。
        self.timer = self.create_timer(0.005, self.publish_due_beats)

        # 逐行上传节拍数组用的定时器，按需创建。
        self.upload_timer = None

        # 下面这些变量描述节拍流程的当前状态。
        self.process = None       # 正在运行的 bpm_analyze.py
        self.song = None          # 当前分析的歌曲
        self.beats = []           # 分析得到的节拍时间戳，单位为毫秒
        self.analysis_done = False  # 节拍分析是否已经产出完整结果
        self.play_pending = False  # 预留：播放先开始、节拍后分析完的场景
        self.schedule_start = None  # 真正出声的单调时钟时间
        self.next_index = 0       # 下一个要发布的节拍在 beats 中的下标
        self.upload_lines = []    # 已经打包好、等待逐行发送的节拍文本
        self.upload_index = 0     # 正在发送第几行
        self.upload_song = None   # 本次上传对应的歌曲
        self.upload_waiting_song = None  # 分析还没完成时记下的等待歌曲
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
            self.analysis_done = False
            self.play_pending = False
            self.schedule_start = None
            self.next_index = 0
            self.upload_waiting_song = None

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
                with self.lock:
                    self.analysis_done = True
                self.publish_status(f"analysis_ready:{song}")
                # ShowManagerNode 只订阅 /music/status，要在那里也告知一次。
                self.show_status_publisher.publish(
                    String(data=f"analysis_ready:{song}")
                )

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
        """收到真正出声状态后，开始节拍计时。"""
        if not message.data.startswith("play_started:"):
            return

        started_song = message.data.split(":", 1)[1]

        with self.lock:
            # 只响应当前正在分析的歌曲，避免串台。
            # 播放节点回报的是绝对路径，与分析时的路径形式可能不同。
            if os.path.basename(self.song or "") != os.path.basename(started_song):
                return

            self.schedule_start = time.monotonic()
            self.next_index = 0
            self.play_pending = False

    def play_request_callback(self, message):
        """播放节点请求预加载节拍，把节拍数组打包后逐行上传给 STM32。"""
        request = message.data.strip()
        song = request.split(":", 1)[1].strip() if ":" in request else request
        if not song:
            self.get_logger().warning("收到空的播放预加载请求")
            self.publish_upload_failed()
            return

        with self.lock:
            # 分析还没结束：记下等待的歌曲，等分析完成后自动补上传。
            if not self.analysis_done:
                self.upload_waiting_song = song
                self.get_logger().info(f"等待节拍分析完成后再上传：{song}")
                return

            # 分析时用的可能是相对路径、播放时用的是绝对路径，
            # 因此只比文件名，避免同一首歌被误判为不一致。
            if os.path.basename(self.song) != os.path.basename(song):
                self.get_logger().error(
                    f"播放请求的歌曲 {song} 与已分析歌曲 {self.song} 不一致"
                )
                self.publish_upload_failed()
                return

            if len(self.beats) < MIN_BEATS_FOR_PLAY:
                self.get_logger().error(
                    f"节拍数量不足（{len(self.beats)}），STM32 无法启动节拍"
                )
                self.publish_upload_failed()
                return

            self.begin_beat_upload(song)

    def begin_beat_upload(self, song):
        """把节拍数组按每行 10 个整数打包。调用本函数时已经持有 lock。"""
        lines = []
        for start in range(0, len(self.beats), BEATS_PER_LINE):
            group = self.beats[start:start + BEATS_PER_LINE]
            text = ",".join(str(value) for value in group)
            lines.append("[" + text)

        self.upload_lines = lines
        self.upload_index = 0
        self.upload_song = song
        self.upload_waiting_song = None

        self.get_logger().info(
            f"开始上传节拍数组：{len(self.beats)} 个节拍，{len(lines)} 行"
        )

        # 逐行发送，避免一次性刷满 UART 导致 STM32 把多行合并成帧。
        if self.upload_timer is None:
            self.upload_timer = self.create_timer(
                BEAT_UPLOAD_INTERVAL_SEC, self.upload_next_line
            )

    def upload_next_line(self):
        """由定时器逐个发送节拍行，发完最后一行上报完成。"""
        with self.lock:
            if self.upload_index >= len(self.upload_lines):
                self.finish_beat_upload()
                return

            line = self.upload_lines[self.upload_index]
            self.upload_index += 1
            total = len(self.upload_lines)
            index = self.upload_index
            song = self.upload_song

        self.stm32_publisher.publish(String(data=line))

        if index >= total:
            with self.lock:
                self.finish_beat_upload(song)

    def finish_beat_upload(self, song=None):
        """停止逐行上传定时器并上报完成。调用本函数时已经持有 lock。"""
        if self.upload_timer is not None:
            self.upload_timer.cancel()
            self.destroy_timer(self.upload_timer)
            self.upload_timer = None

        count = len(self.beats)
        self.upload_lines = []
        self.upload_index = 0
        self.upload_song = None

        self.get_logger().info(f"节拍数组上传完成，共 {count} 个节拍")
        self.publish_status(f"beats_uploaded:{count}")
        self.play_status_publisher.publish(
            String(data=f"beats_uploaded:{count}")
        )

    def publish_due_beats(self):
        """由 ROS2 定时器调用，发布已经到时间的节拍（仅调试输出）。"""
        with self.lock:
            # 分析完成前被请求过，就在此时补上上传。
            if (
                self.upload_waiting_song is not None
                and self.analysis_done
                and len(self.beats) >= MIN_BEATS_FOR_PLAY
                and self.upload_song is None
            ):
                pending_song = self.upload_waiting_song
                if os.path.basename(self.song or "") == os.path.basename(
                    pending_song
                ):
                    self.begin_beat_upload(pending_song)
                else:
                    self.upload_waiting_song = None
                    self.publish_upload_failed()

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
            if self.upload_timer is not None:
                self.upload_timer.cancel()
                self.destroy_timer(self.upload_timer)
                self.upload_timer = None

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

    def publish_upload_failed(self):
        """节拍数组无法上传时通知调度和播放节点。"""
        self.get_logger().error("节拍数组上传失败")
        self.publish_status("beats_upload_failed")
        self.play_status_publisher.publish(
            String(data="beats_upload_failed")
        )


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