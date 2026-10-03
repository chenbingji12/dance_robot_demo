import wiringpi
import rclpy
from std_msgs.msg import String

def stop_robot():
    pass
def dancing():
    pass
def move(param):
    
    #按空格分割参数
    parts=param.split()

    v=float(parts[0])
    w=float(parts[1])

    print(f'move: {v}, {w}')

def gesture_begin():

    return 'GESTURE'

def move_center():

    return 'MOVE_TO_CENTER'