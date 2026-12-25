# Autonomous Collision-Avoidance Robot

A Raspberry Pi robot that follows a moving target and backs away to avoid collisions, holding a set distance from it with closed-loop feedback control. Built and tested in the lab for ECOR 1032 (Circuits and Mechatronics) at Carleton University, Fall 2026.

![The robot tracking a moving target with PD control](media/pd-tracking.gif)

*PD control in action: the robot reverses as the target comes close, then settles as it moves away. The LCD shows the controller output and the distance error in cm.*

## How it works

An ultrasonic sensor measures the distance to an object up to 2 m away. Twenty times a second, a controller compares that distance with the setpoint and sets the wheel speed to close the gap. Three controllers are implemented:

| Controller | How it responds | Result |
|---|---|---|
| Bang-bang | Full speed forward or backward, depending on which side of the setpoint the object is | Fast, but overshoots and oscillates around the setpoint |
| Dead-band | Like bang-bang, but stays still inside a ±3 cm zone around the setpoint | No oscillation, but can rest anywhere inside the zone |
| PD (proportional-derivative) | Speed grows with the error, and the derivative term brakes as the error shrinks | Smooth approach with no overshoot |

![Simulated robot response comparing bang-bang, dead-band and PD control](media/controller-comparison.svg)

*Output of `simulate.py`, which models motor lag and sensor delay. Bang-bang keeps swinging about 6 cm around the setpoint, dead-band stops 2 cm off, and PD settles within 0.3 cm with no overshoot.*

## Code

```
robot/controllers.py   Bang-bang, dead-band and PD controllers (pure Python, no hardware needed)
robot/hardware.py      Motors, ultrasonic sensor, LCD, buzzer, status LED and stop switch
track.py               Main program that runs a controller on the robot
simulate.py            Compares the three controllers on a simulated robot
tests/                 Unit tests for the controllers
```

Safety features: if nothing is in range, the robot stops rather than driving forward at full speed, and pressing the limit switch stops it at any time.

## Running it

On the Raspberry Pi:

```bash
pip install -r requirements.txt
python track.py --mode pd --setpoint 20      # or --mode deadband / --mode bangbang
```

On any computer, without the robot:

```bash
pip install matplotlib pytest
python simulate.py     # prints a summary and saves the comparison chart
pytest                 # runs the controller tests
```

## Hardware

| Part | Connection |
|---|---|
| Raspberry Pi | Runs the control loop in Python |
| HC-SR04 ultrasonic sensor | GPIO 23 (trigger), GPIO 24 (echo) |
| 2 DC gear motors + L298 H-bridge | PWM on GPIO 5/0 (left) and 6/7 (right) |
| 16x2 LCD | I2C, address 0x27 |
| Passive buzzer, status LED | GPIO 16, GPIO 19 |
| Limit switch (stop button) | GPIO 20 with internal pull-up |

The robot also carries a servo, a stepper motor and a rotary encoder, which were used in other labs.

## Circuit simulation

Alongside the robot, I simulated 5 analog circuits in KiCad, including an analog PID controller and a second-order Sallen-Key low-pass filter.

## Photos

<table>
  <tr>
    <td width="50%"><img src="media/robot-angle.jpg" alt="The robot from a 45-degree angle"></td>
    <td width="50%"><img src="media/robot-side.jpg" alt="Front view"></td>
  </tr>
  <tr>
    <td width="50%"><img src="media/robot-top.jpg" alt="Side view"></td>
    <td width="50%"><img src="media/robot-front.jpg" alt="Top view"></td>
  </tr>
</table>

[Video: live distance readout on the LCD](media/distance-readout-demo.mp4) (10 s)

## Skills

Python, Raspberry Pi, GPIO, PWM, I2C, feedback control (bang-bang, dead-band, PD), sensor and motor interfacing, simulation, unit testing, KiCad
