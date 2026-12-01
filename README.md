## ARMageddon

## Team members
Nathaniel Laurent and Samin Bhan

## Project description

ARMageddon is a custom-CADed sensor sleeve that teleoperates the SO-101 (Hugging Face 6-DOF robot arm). You put the sleeve on, do a quick calibration, and then end effector tracks wherever your hand is in 3D space and its orientation and a force sensor in your hand opens and closes the gripper.


## Member contribution
Nathaniel handled sensor bring-up and the kinematics math. That includes getting the ADS1015 ADC (force sensor) and the elbow potentiometer reading cleanly, writing the BNO085 IMU driver (i2c, quaternion parsing), and implementing both the forward and inverse kinematics. (The slightly modified i2c driver is not confirmed to be completely robust since it uses a non-standard clock rate and was tuned just for our use case.)
Files: ik.c, fk.c, ads.c, bno.c, math.c, control.c, sensors.c 

Samin handled the robot firmware integration, the CAD, and the motor tooling. On the firmware side: the servo control stack in so101.c (per-joint limits, angle-to-tick mapping, clamping, IK-solution selection, slew-rate limiting), the low-level UART layer in feetech.c (Feetech packet building, sync-write, checksums, torque control, ping/read), and the quaternion math library in quaternionops.c. On the mechanical side: the full CAD of the sleeve (the IMU and sensor holders, and a two-piece device that interfaces with the elbow potentiometer so it tracks the elbow joint rigidly).
Files: so101.c, feetech.c, quaternionops.c

Samin also wrote a set of Python scripts (built on Feetech's SDK) that were needed for: assigning and re-assigning motor IDs over USB, setting the bus baud rate to 500K, sweeping each joint's encoder range by hand to find its mechanical limits, and a few other key functions.

We suggest you look at the following files for the most involved work that we completed and demonstrates the core skills that 107E covers:
bno.c, fk.c, ik.c, feetech.c, so101.c

## References
Shintemirov, A.; Taunyazov, T.; Omarali, B.; Nurbayeva, A.; Kim, A.; Bukeyev, A.; Rubagotti, M. An Open-Source 7-DOF Wireless Human Arm Motion-Tracking System for Use in Robotics Research. Sensors 2020, 20(11), 3082. https://www.mdpi.com/1424-8220/20/11/3082
— This was our primary design reference for how to teleoperate an arm. We adopted their core engineering decisions, most notably using a potentiometer at the elbow instead of a third IMU, and the quaternion-based forward kinematic model.

Feetech STS Servo Communication Protocol Manual — https://files.seeedstudio.com/wiki/robotics/Actuator/feetech/Communication_Protocol_Manual.pdf — We used this to understand the servo packet format (headers, checksums, the sync-write instruction, the register map).

Feetech Python SDK (scservo_sdk) — Used as-is for certain configuration and bench testing (assigning IDs, setting baud to 500K, reading encoder positions). We chose to do configuration in Python through the SDK rather than reimplement EEPROM access in C, since communicating over UART to the Waveshare V1.1 adapter already used the same pins we needed for printf debugging, so the SDK saved us from writing a lot of C just to configure motors. (For example, this is how we ran the arm at 500K instead of its 1M default, because the Mango Pi wasn't handling 1M cleanly.)

Math library approximations (math.c) — our fast trig and inverse-trig routines are based on published approximation methods rather than the standard library, since library calls are too slow for a real-time embedded loop:

- fast_atan2 — https://www.dsprelated.com/showarticle/1052.php — Nic Taylor, "How to Find a Fast Floating-Point atan2 Approximation" (2017). Our coefficients (0.97239411, -0.19194795) come directly from this Remez-minimax derivation.
- fast_acos — https://developer.download.nvidia.com/cg/acos.html (NVIDIA Cg Standard Library acos) and https://github.com/Patapom/GodComplex/blob/master/Tests/TestHBIL/Shaders/FastMath.hlsl
- sqrtf — https://en.wikipedia.org/wiki/Methods_of_computing_square_roots — classic Newton-Raphson / Heron's method.
- sinf / cosf — Taylor (Maclaurin) series with range reduction to [-pi, pi] and the identity cos(x) = sin(x + pi/2) (https://en.wikipedia.org/wiki/Taylor_series#Trigonometric_functions). 

## Self-evaluation
This was an amazing experience. We practically lived in the Packard basement for the last few days, and while a double all-nighter was rough in the moment, we're really proud of what we pulled off. We have a working system that accurately drives the robot's end effector to wherever your hand is in 3D space, and after getting a replacement servo we have gripper now too so we achived our full goal. The arm can be intuitively controlled by the user after calibration to pick up and manipulate objects

Some of the challenges we worked through:

Switching arms: We started out wanting to use the Chris Annin AR4 arm (much bigger, metal), but it needed a USB driver and didn't do slave-to-slave communication the way we needed, so we switched to the SO-101 driven over UART.

Getting the sensors up at all. Just getting I2C working with the BNO085 IMUs was a major hurdle — the D1's TWI controller doesn't handle the BNO's clock stretching, so we had to patch our I2C layer. This involved creating a bus unstuck function that raises and lowers the bus 9 times. The BNO has a special packet format of sending and recieving i2c messages, unlike the typical register system. This meant reading through the datasheet closely just for the specific functions we needed to get the rotation vector from each IMU

Building an FK/IK pipeline that was actually accurate took tens of hours of calibration on its own — link lengths, frame alignment, calibration offsets, and a scale factor to map our arm's reach into the robot's smaller workspace. We learned how to calculate the inverse kinematics for a 5 DOF arm and implemented specific methods for choosing between which solution the arm should replicate.

We over-drove one joint during testing and it stopped working reliably outside a narrow encoder range. Since all six STS3215 motors are identical, we physically swapped the damaged one into the least-critical position (the gripper), re-IDed the healthy motor into its place over USB, and built in clamping and slew-rate limiting so it couldn't happen again.

Feetech's UART protocol. Understanding Feetech's custom packet format (half-duplex bus, the sync-write structure, the checksum error correction) took lots of time.

The sleeve went through many design rounds so it would move properly with the arm while staying rigid enough at the elbow joint to track it accurately.

On demo day, somehow when we moved our setup over to Gates it stopped working. We don't know the exact issue, but we think it was something with calibration that was throwing off communication with the arm — frustrating, because we'd had a clean working demo (minus the gripper) right before we packed up. We also got a replacement motor from Amazon that evening, after the demo, so we installed it and finally hit our full goal: teleoperation with picking something up, as shown in the video.

Overall we came away knowing a lot more about sensor integration, CAD, robotics kinematics, and how to send data in custom formats for a specific piece of firmware over a constrained bus. That last skill, packing and parsing bytes exactly the way a device expects, is something we're a lot more fluent in now than when we started.
