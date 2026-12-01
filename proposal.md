## Project Name:  ARMageddon - Wearable Sleeve Teleoperation of the AR4 Robot Arm

## What We're Doing
Building a sleeve you wear on your arm that controls a 6-DOF AR4 robot arm in real time. IMUs on the upper arm and hand plus a potentiometer at the elbow track your arm pose, the Mango Pi reads everything over I2C, computes your hand's position in 3D space using forward kinematics, solves IK to map that to the AR4's joint angles, and sends commands over UART to the Teensy. Squeeze your palm and the gripper closes.
What We Want to Learn
- Reading IMU and ADC sensors on a bare metal machine over I2C
- Orchestrate real time robot control through transmission of joint angles
- Perform quaternion math, forward kinematics, inverse kinematics calculations for a human & robotic arm
- Enable UART communication between two microcontrollers to transmit commands in real time.

## Core Goals
End-effector IK tracking where the robot's hand follows where the user’s hand is in 3D space in real time. Shoulder, elbow, and wrist are all tracked for 7 DOF tracking of a human arm. A force closes the gripper. T-pose calibration on startup. Demo includes picking up an object intuitively.
Stretch Goals
Live FK visualization on screen using the CS107E graphics library, showing a 3D arm model moving alongside the real arm.
Backup Goals
If IK proves too unstable, fall back to direct joint-space mapping where the robot copies your joint angles instead of tracking your hand position. This should be much easier, since it removes the need to perform forward and inverse kinematics to determine the end effector position of the robot.
We may also use S0-101 robot arm from Hugging Face in case our AR4 is not working.
https://huggingface.co/docs/lerobot/so101

## Parts and Budget
2x Adafruit BNO085 IMU ($50) from Adafruit
1x ADS1015 ADC ($10) from Adafruit
1x B10K potentiometer 10-pack ($8) from Amazon
1x DIYables FSR402 ($8) from Amazon
Compression sleeve, fingerless glove, velcro straps ($35) from Amazon
Qwiic cable kit ($18) from Amazon
Silicone wire, misc ($13) from Amazon

## Team and Responsibilities
Nathanial: I2C sensor integration (BNO085 IMUs + ADS1015 over I2C), calibration (potentiometer glitch filter, T-pose logic)
Samin: Quaternion library (data type + math operations), arm communication (UART library to AR4 Teensy, open vs closed loop decision), CAD (3D printed housings, sleeve design)
Both: Forward kinematics (compute 3D hand position from sensor data) and inverse kinematics (solve AR4 joint angles from that position), integration and debugging

## Schedule
Wednesday Lab 2: Demo both BNO085s and potentiometer reporting values. Cant demo in lab bc we cant bring robot all the way but have one robot joint moving on command from Mango Pi over UART.
Wednesday through Sunday: Full pipeline: sensor reads, FK, IK, joint commands. Add FSR gripper + build and wear the sleeve.
Sunday through Tuesday: Polish (including error correction and better calibration) , visualization stretch goal if time, practice demo end to end multiple times.
Final Demo Wednesday: Show arm end-effector tracking the user’s hand in real time and picking up an object.
