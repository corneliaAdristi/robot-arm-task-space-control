# Robot Arm Task-Space Control

Group coursework from the Robotics and Mechatronics classes at the Department of Electrical Engineering, Universitas Indonesia (2022 to 2023). Both projects move the tip of a robot arm along a straight line in Cartesian space with the same control structure:

1. forward kinematics gives the current tip position from the joint angles
2. a linear trajectory generator gives the desired position
3. a PID controller acts on the position error in task space
4. the inverse Jacobian converts the PID output to joint commands

## Projects

### `planar_2dof`: two-link planar arm on an ESP32

Firmware for a two-link planar arm driven by two DC motors with quadrature encoders through an H-bridge driver.

* joint angles are measured with encoder interrupts (620 pulses per revolution)
* the tip moves back and forth along a 0.2 m diagonal line, 2 s per stroke
* PID gains: Kp 40, Ki 1, Kd 20, with a 20 ms control step
* the 2x2 Jacobian is inverted analytically with the adjugate and the determinant
* every step is printed over serial as CSV

`planar_2dof/logs/line_tracking_log.csv` is a log recorded from the hardware (about 14 s). Columns: time, commanded tip position, measured tip position, PID outputs, joint references, joint angles and stroke direction.

### `arm_6dof`: six-axis arm, firmware and simulator

The same controller extended to a six-axis hobby servo arm, tracking a line in x, y and z.

* `arm_6dof/arm_6dof/arm_6dof.ino` is the ESP32 firmware. It uses the `ESP32_Servo` library and writes the six joint angles to the servos.
* `arm_6dof/simulator/` is a desktop simulator in C with OpenGL and GLUT. It runs the same control loop, models each joint as a first-order motor and draws the arm in three views.

The forward kinematics and the Jacobian are written out in closed form from the link parameters of the arm.

## Building

**Firmware.** Open the `.ino` file in the Arduino IDE with the ESP32 board package installed, select the board and upload. Pin assignments are at the top of each sketch. The planar arm sketch uses `ledcSetup` and `ledcAttachPin`, so it needs version 2.x of the ESP32 core.

**Simulator.** Needs `g++`, freeglut and OpenGL (Linux or Cygwin).

```bash
cd arm_6dof/simulator
g++ -O2 -DSHM -DHZ=100 planargl.c -lglut -lGLU -lGL -lm -o planar
./planar
```

## Status

The code is kept as it was used in class. Only the comments in the six-axis sketch were translated to English. For this repository the two sketches and the simulator went through a C++ syntax check against stand-in headers. They were not rebuilt with the ESP32 core or with freeglut.

## Credits

This was group work done with classmates, and this repository is a record of the team's code. The simulator source still carries the name of the teammate who prepared it in its window titles.

The OpenGL simulator is built on the course template by **Dr. Abdul Muis, M.Eng.**, Autonomous Control Electronics (ACONICS) Research Group, Department of Electrical Engineering, Universitas Indonesia. The window setup, drawing helpers and serial code come from that template. The kinematics, Jacobian, controller and trajectory code were written for the assignments.
