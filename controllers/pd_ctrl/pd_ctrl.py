"""my_controller controller."""

from controller import Robot
import math


#####################
#J=0.014
#m=1.2kg
#h=0.12m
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

Kp = 0.7
Kd = 0.1

target_pitch =0.0  # 目标俯仰角，转换为弧度
max_torque = 2.0

while robot.step(timestep) != -1:


    RPY_value = IMU_center.getRollPitchYaw()
    current_pitch = RPY_value[1]
    error = target_pitch - current_pitch

    # D 项直接使用陀螺仪俯仰角速度（绕 Y 轴，单位 rad/s）
    gyro_value = TWR_center.getValues()
    error_dot = -gyro_value[1]
    control_torque = Kp * error + Kd * error_dot
    control_torque = max(-max_torque, min(max_torque, control_torque))
   
    
    right_motor.setTorque(control_torque/2)
    left_motor.setTorque(control_torque/2)
    
    print(timestep)
    print(f"Pitch: {math.degrees(current_pitch):.2f}°, Err: {math.degrees(error):.2f}°, Torque: {control_torque:.3f}")
    count = count + 1
    
