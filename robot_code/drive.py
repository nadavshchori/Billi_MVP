from math import *
import numpy as np

#cm, radians,
R = 15 #wheel deistance from center
WHEEL_R = 6 

#refrenced to https://control.ros.org/jazzy/doc/ros2_controllers/doc/mobile_robot_kinematics.html#mobile-robot-kinematics

A_MATRIX = np.array([[sin(pi/4),  -cos(pi/4),   -R],
                    [sin(3*pi/4), -cos(3*pi/4), -R],
                    [sin(5*pi/4), -cos(5*pi/4), -R],
                    [sin(7*pi/4), -cos(7*pi/4), -R]])


class Robot():
    '''
    Robot objects
    holds the robot's position and PID variables
    '''
    def __init__(self, x, y, theta):
        self.pos = np.array([x, y, theta])
        self.prev_pos = np.array([0, 0, 0])
        
        self.prev_error = 0
        self.prev_error_theta = 0
        
        self.integral_error = 0
        self.integral_error_theta = 0

    def get_pos(self):
        return self.pos

    def update_pos(self, delta):
        self.prev_pos = self.pos
        self.pos = self.pos + delta




def recieve_data(): # -> #np.array([p1, p2, p3, p4, theta, time])
    pass

def transmit_data(w_):
    '''sends data to arduino'''
    pass





def center_to_omni_calc(v_): #-> [w1, w2, w3, w4]
    #reverse matrics
    
    w_ = 1/WHEEL_R * np.matmul(A_MATRIX, v_)
    return w_

def omni_to_center_calc(w_): #w1, w2, w3, w4
    #w_ = np.array([w1, w2, w3, w4])
    A_pseudoinverse = np.linalg.pinv(A_MATRIX)
    v_ = WHEEL_R * np.matmul(A_pseudoinverse, w_)
    return v_




def PID(robot: Robot, target, dt):
    '''
    parameters: robot - Robot object
                target - np.array
                dt - time diffrence between consecutive samples

    the method calculates wheels velocity using a PID control on the position error.
   
    return: desired center of mass velocity
    '''

    kp = 1
    ki = 0
    kd = 0


    kp_t = 1
    ki_t = 0
    kd_t = 0

    delta = target - robot.get_pos()

    delta_coor = delta[:2]
    delta_theta = delta[2]

    dist = np.linalg.norm(delta_coor)

    dir = delta_coor/dist #normalizing the direction

    error = dist

    #derivative:
    dedt = (error - robot.prev_error)/dt

    #integral
    integral_error = robot.integral_error + error*dt


    u = kp*error + ki*integral_error + kd*dedt  #calculate desired velocity

    error_theta = delta_theta
    dedt_theta = (error_theta - robot.prev_error_theta)/dt
    integral_error_theta = robot.integral_error_theta + error_theta*dt

    w = kp_t*error + ki_t*integral_error_theta + kd_t*dedt_theta  #calculate desired rotational velocity


    #updating prevs:
    robot.prev_error = error
    robot.prev_error_theta = error_theta

    robot.integral_error = integral_error
    robot.integral_error_theta = integral_error_theta
    
    #return v_:
    return np.array([dir[0] * u, dir[1] * u, w])



def within_limits(w_):
    '''
    parameters: w_ np.array
    limits the highest value to be 255. (only normalizing down)
    return: new w_
    '''




prev_data = np.array([0, 0, 0, 0, 0, 0]) #[p1, p2, p3, p4, theta, time]



def go_to(x, y, theta):
    
    robot = Robot(0, 0, 0) #robot initializing...
    target = np.array([x, y, theta])
    while True:    
        data = recieve_data() #np.array([p1, p2, p3, p4, theta, time])
        
        delta_wheels = data - prev_data
        delta_t = delta_wheels[-1]
        v_ = delta_wheels/delta_t
        w_ = v_[:4] #wheel velocities
        V_cm = omni_to_center_calc(w_) 
        delta_cm_encoders = V_cm * delta_t


        #IMU code ----
        

        #updating robot position:
        delta_cm_IMU = delta_cm_encoders #only for now...

        delta_pos_estimate = (delta_cm_encoders + delta_cm_IMU)/2 #arbirary choise

        robot.update_pos(delta_pos_estimate)



        #running PID:
        V_target_cm = PID(robot, target) #target PID speed

        W_target = center_to_omni_calc(V_target_cm) #target wheels speed

        within_limits()

        #updating prev pos:
        robot.prev_pos = robot.pos

        transmit_data(W_target)





