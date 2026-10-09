import os
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


VISION_PYTHON = "/home/orangepi/Desktop/competition/.venv/bin/python"

# 十字点识别是否顺带按 5 秒两段时序拍照，以及照片保存的根目录。
CROSS_CAPTURE_ENABLED = False
CROSS_CAPTURE_DIR = "/home/orangepi/Desktop/competition/photo"


def _cross_capture_args():
    """十字点脚本参数：始终关闭窗口，按开关追加拍照目录。"""
    args = ["--no-display"]
    if CROSS_CAPTURE_ENABLED:
        args.extend(["--capture-dir", CROSS_CAPTURE_DIR])
    return args

VISION_KINDS = {
    "gesture": {
        "script": "/home/orangepi/Desktop/competition/gesture.py",
        "prefix": "GESTURE:",
        "topic": "/vision/gesture",
        "service": "/vision/start",
        "label": "手势",
        "args": [],
    },
    "cross": {
        "script": "/home/orangepi/Desktop/competition/xunji.py",
        "prefix": "CROSS:",
        "topic": "/vision/cross",
        "service": "/vision/cross/start",
        "label": "十字点",
        "args": _cross_capture_args(),
    },
}


class VisionAdapterNode(Node):
    """启动视觉识别程序，并把它的文本结果转换为 ROS2 话题。"""

    def __init__(self):
        super().__init__("vision_adapter_node")

        self.kinds = {}
        for name, config in VISION_KINDS.items():
            kind = dict(config)
            kind["name"] = name
            kind["publisher"] = self.create_publisher(String, kind["topic"], 10)
            self.kinds[name] = kind

        self.start_service = self.create_service(
            SetBool,
            VISION_KINDS["gesture"]["service"],
            lambda request, response: self.start_callback(
                "gesture", request, response
            ),
        )
        self.cross_start_service = self.create_service(
            SetBool,
            VISION_KINDS["cross"]["service"],
            lambda request, response: self.start_callback(
                "cross", request, response
            ),
        )

        self.process = None
        self.process_kind = None
        self.process_lock = threading.Lock()

        self.get_logger().info("vision_adapter_node started")

    def start_callback(self, kind_name, request, response):
        """根据 Service 请求启动或停止对应的视觉脚本。"""
        kind = self.kinds[kind_name]

        if request.data:
            with self.process_lock:
                if (
                    self.process is not None
                    and self.process.poll() is None
                    and self.process_kind == kind_name
                ):
                    response.success = True
                    response.message = kind["label"] + "识别已在运行"
                    return response

                self._stop_process_locked()

                try:
                    self._start_process_locked(kind)
                except Exception as error:
                    response.success = False
                    response.message = kind["label"] + "启动失败: " + str(error)
                    self.get_logger().error(response.message)
                    return response

            response.success = True
            response.message = kind["label"] + "识别已启动"
            self.get_logger().info("已启动" + kind["label"] + "识别程序")
            return response

        self._stop_process()
        response.success = True
        response.message = kind["label"] + "识别已停止"
        self.get_logger().info("已停止" + kind["label"] + "识别程序")
        return response

    def _start_process_locked(self, kind):
        """在持有 process_lock 时启动视觉子进程。"""
        if not os.path.isfile(VISION_PYTHON):
            raise FileNotFoundError("找不到虚拟环境 Python：" + VISION_PYTHON)
        if not os.path.isfile(kind["script"]):
            raise FileNotFoundError("找不到视觉脚本：" + kind["script"])

        environment = os.environ.copy()
        environment["PYTHONUNBUFFERED"] = "1"
        environment["XDG_RUNTIME_DIR"] = "/run/user/1000"
        environment["PULSE_SERVER"] = "unix:/run/user/1000/pulse/native"

        process = subprocess.Popen(
            [VISION_PYTHON, kind["script"], *kind["args"]],
            cwd=os.path.dirname(kind["script"]),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=environment,
        )
        self.process = process
        self.process_kind = kind["name"]

        threading.Thread(
            target=self._read_stdout,
            args=(process, kind),
            daemon=True,
        ).start()
        threading.Thread(
            target=self._read_stderr,
            args=(process, kind),
            daemon=True,
        ).start()

    def _read_stdout(self, process, kind):
        """读取视觉脚本的标准输出，只处理对应前缀的协议行。"""
        prefix = kind["prefix"]
        try:
            for line in process.stdout:
                line = line.strip()
                if not line.startswith(prefix):
                    continue

                result = line[len(prefix):].strip()
                if not result:
                    self.get_logger().warning("收到空的视觉结果，已忽略")
                    continue

                message = String()
                message.data = result
                kind["publisher"].publish(message)
                self.get_logger().info("发布视觉结果：" + result)
        finally:
            if process.stdout is not None:
                process.stdout.close()
            return_code = process.wait()
            with self.process_lock:
                if self.process is process:
                    self.process = None
                    self.process_kind = None
            if return_code == 0:
                self.get_logger().info(kind["label"] + "识别程序已正常退出")
            else:
                self.get_logger().error(
                    kind["label"] + "识别程序异常退出，返回码：" + str(return_code)
                )

    def _read_stderr(self, process, kind):
        """把视觉脚本的普通日志转发到 ROS2 日志，不发布为识别结果。"""
        label = kind["label"]
        try:
            for line in process.stderr:
                line = line.strip()
                if line:
                    self.get_logger().info("[" + label + "] " + line)
        finally:
            if process.stderr is not None:
                process.stderr.close()

    def _stop_process(self):
        """停止视觉子进程，确保摄像头能够释放。"""
        with self.process_lock:
            self._stop_process_locked()

    def _stop_process_locked(self):
        """在持有 process_lock 时停止视觉子进程。"""
        process = self.process
        self.process = None
        self.process_kind = None

        if process is None or process.poll() is not None:
            return

        process.terminate()
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            self.get_logger().warning("视觉程序未及时退出，强制结束")
            process.kill()
            process.wait()

    def destroy_node(self):
        self._stop_process()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisionAdapterNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()