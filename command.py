import wiringpi
import rclpy
from std_msgs.msg import String
from . import command_fuc as cf

# 定义手势识别指令
GESTURE_COMMANDS = {
    "open": "gesture:open",
    "close": "gesture:close",
    "1": "gesture:1",
    "2": "gesture:2",
    "3": "gesture:3",
    "4": "gesture:4",
}

# 定义stm32命令, 第一个元素1为完全匹配,0为前缀匹配后传参， 第二个元素为回调函数
stm32_command={
    'robot has stopped':(1,cf.stop_robot),
    'speed:':(0,cf.move),
}

stm32_status={
    'dancing':cf.dancing,
}

voice_event={
    'move_center':cf.move_center,
    'gesture_begin':cf.gesture_begin,
}

# 处理stm32命令
def stm32_command_callback(cmd):
    for key in stm32_command:
        # 完全匹配
        if stm32_command[key][0]==1:
            if cmd==key:
                stm32_command[key][1]()
                break
        # 前缀匹配后传参
        elif stm32_command[key][0]==0:
            if cmd.startswith(key):
                stm32_command[key][1](cmd[len(key):])
                break
        print(f'stm32_command_callback: {cmd}')
    else:
        print(f'stm32_command_callback: {cmd} not found')

# 处理stm32状态
def stm32_status_callback(status):
    if status in stm32_status:
        stm32_status[status]()
        print(f'stm32_status_callback: {status}')
    else:
        print(f'stm32_status_callback: {status} not found')

# 处理语音模块指令
def voice_event_callback(event):
    if event in voice_event:
        result = voice_event[event]()
        print(f'voice_event_callback: {event}')
        return result
    else:
        print(f'voice_event_callback: {event} not found')
        return None
