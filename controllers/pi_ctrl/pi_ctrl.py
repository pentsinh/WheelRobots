"""my_controller controller."""

from controller import Robot
import math


#####################
#J=0.014
#m=1.2kg
#h=0.012m
#
#####################


# create the Robot instance.
robot = Robot()

# get the time step of the current world.
timestep = int(robot.getBasicTimeStep())

# 获取设备
right_motor = robot.getDevice('RightMotor')
left_motor = robot.getDevice('LeftMotor')

IMU_center = robot.getDevice('InertialUnit')
IMU_center.enable(timestep)

TWR_center = robot.getDevice('TWRGyro')
TWR_center.enable(timestep)

# --- 配置扰动参数 ---
DISTURBANCE_STEPS = 1       
DISTURBANCE_TORQUE = 0.1     # 扰动扭矩大小 (单位：Nm)
# -----------------------




count=0

while (robot.step(timestep) != -1) & (count <= DISTURBANCE_STEPS):
    # === 阶段一：施加扰动 ===
    # 给两个电机相同的扭矩，利用加速度让车身产生俯仰 (Pitch) 倾斜        
    right_motor.setTorque(DISTURBANCE_TORQUE)
    left_motor.setTorque(DISTURBANCE_TORQUE)
    print(f"Step {count}: Applying Disturbance Torque")
    count = count + 1
    
count=0


# PI 控制参数（现在 I 通过 a/(s+1) 实现）
Kp = 2.5
a = -0.5        #I 项的滤波器参数
integrator_state = 0.0    # I 项的状态变量，初始为 0

target_pitch =0.0  # 目标俯仰角，转换为弧度
max_torque = 2.0
dt = timestep / 1000.0

t0=robot.getTime()  # 获取当前时间，作为控制循环的起始时间
t=0

while robot.step(timestep) != -1:


    RPY_value = IMU_center.getRollPitchYaw()
    current_pitch = RPY_value[1]
    error = current_pitch
    #################################################################
    integrator_state += dt * (-integrator_state + a * error)
    u_I = integrator_state
    #####################################################################
    # t=robot.getTime() - t0  # 计算当前时间与起始时间的差值，作为控制循环的时间变量
    # integrator_state += error*math.exp(t)*dt
    # u_I = a * math.exp(-t)*integrator_state
    #####################################################################
    control_torque = Kp * error + u_I
    control_torque = max(min(control_torque, max_torque), -max_torque)
    
    
    right_motor.setTorque(control_torque/2)
    left_motor.setTorque(control_torque/2)
    
    print(timestep)
    print(f"Pitch: {math.degrees(current_pitch):.2f}°, Err: {math.degrees(error):.2f}°, Torque: {control_torque:.3f}")
    
count = count + 1
    
