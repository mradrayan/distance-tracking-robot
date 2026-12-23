"""Compare the three controllers on a simulated robot, with no hardware needed.

The model includes the two effects that make real robots hard to control:
the wheels take time to speed up (motor lag), and the sensor reading is
slightly out of date (measurement delay).

Usage:
    python simulate.py              # prints a summary and saves controller-comparison.png
"""
from collections import deque

from robot.controllers import BangBang, DeadBand, PD

DT = 0.05             # s, control loop period
DURATION = 6.0        # s
START_CM = 45.0       # starting distance to the object
SETPOINT_CM = 20.0
MAX_SPEED_CM_S = 40.0 # wheel speed at 100% duty cycle
MOTOR_LAG_S = 0.25    # time constant for the wheels to reach a new speed
SENSOR_DELAY_STEPS = 2


def run(controller):
    distance, wheel_speed = START_CM, 0.0
    readings = deque([distance] * (SENSOR_DELAY_STEPS + 1), maxlen=SENSOR_DELAY_STEPS + 1)
    times, distances = [], []
    for step in range(int(DURATION / DT)):
        command = controller.update(readings[0], DT)
        target_speed = command / 100.0 * MAX_SPEED_CM_S
        wheel_speed += (target_speed - wheel_speed) * DT / MOTOR_LAG_S
        distance -= wheel_speed * DT          # driving forward closes the gap
        readings.append(distance)
        times.append(step * DT)
        distances.append(distance)
    return times, distances


def summarize(name, distances):
    overshoot = max(0.0, SETPOINT_CM - min(distances))
    tail = distances[-int(1.0 / DT):]
    swing = max(tail) - min(tail)
    final_error = abs(tail[-1] - SETPOINT_CM)
    print(f"{name:<10} overshoot {overshoot:5.1f} cm   swing in last 1 s {swing:5.1f} cm"
          f"   final error {final_error:4.1f} cm")


def main():
    results = {
        "Bang-bang": run(BangBang(setpoint=SETPOINT_CM)),
        "Dead-band": run(DeadBand(setpoint=SETPOINT_CM)),
        "PD": run(PD(setpoint=SETPOINT_CM)),
    }
    for name, (_, distances) in results.items():
        summarize(name, distances)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("Install matplotlib to save the plot.")
        return

    fig, ax = plt.subplots(figsize=(8, 4.2), dpi=150)
    for name, (times, distances) in results.items():
        ax.plot(times, distances, label=name, linewidth=1.8)
    ax.axhline(SETPOINT_CM, color="gray", linestyle="--", linewidth=1, label="Setpoint")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Distance to object (cm)")
    ax.set_title("Simulated response: holding 20 cm from an object")
    ax.legend(frameon=False)
    ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig("controller-comparison.png")
    print("Saved controller-comparison.png")


if __name__ == "__main__":
    main()
