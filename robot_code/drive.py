from math import *
import numpy as np

#cm, radians,
R = 15 #wheel deistance from center
WHEEL_R = 6 

#refrenced to https://control.ros.org/jazzy/doc/ros2_controllers/doc/mobile_robot_kinematics.html#mobile-robot-kinematics

A_MATRIX = np.array([[sin(pi/2),   -cos(pi/2),   -R],
            [sin(3*pi/2), -cos(3*pi/2), -R],
            [sin(5*pi/2), -cos(5*pi/2), -R],
            [sin(7*pi/2), -cos(7*pi/2), -R]])

class Wheel():
    def __init__(self, x, y, speed, position):
        pass


class Robot():
    def __init__(self):
        #x, y, vel
        pass


def get_arduino_data(): # -> [v1, v2, v3, v4, theta]
    pass

def set_wheel_at_power(power):
    '''sends data to arduino'''
    pass





def center_to_omni_calc(Vx, Vy, Wz): #-> [v1, v2, v3, v4]
    #reverse matrics
    w_ = 1/WHEEL_R * 

    raw = [wheel_fl, wheel_fr, wheel_bl, wheel_br]
    norm = [float(i)/max(raw) for i in raw]

    return norm



def drive_to_dir(dir): # -> None
    '''sending data to arduino using set_wheel_at_power'''
    pass

def PID(robot: Robot, target):
    pass

def go_to(x, y, theta):

    while True:    
        data = get_arduino_data() #[p1, v1, p2, v2, v3, v4, theta]


        
        # - odometry- update robot pos

        # - PID: calculate motors power

        # - update arduino
    


