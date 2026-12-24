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

    labels = {
        "Bang-bang": "Bang-bang (full speed, no tolerance)",
        "Dead-band": "Dead-band (\u00b13 cm tolerance)",
        "PD": "PD (Kp = 2.5, Kd = 0.6)",
    }
    plt.rcParams["svg.fonttype"] = "none"
    fig, ax = plt.subplots(figsize=(9, 4.8), dpi=150)
    for name, (times, distances) in results.items():
        ax.plot(times, distances, label=labels[name], linewidth=2)
    ax.axhline(SETPOINT_CM, color="gray", linestyle="--", linewidth=1,
               label=f"Setpoint ({SETPOINT_CM:.0f} cm)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Distance from robot to target (cm)")
    fig.suptitle("Simulated Robot Response: Bang-Bang vs. Dead-Band vs. PD Control",
                 fontsize=13, fontweight="bold", x=0.06, ha="left")
    ax.set_title(f"Robot starts {START_CM:.0f} cm from the target and drives to hold "
                 f"{SETPOINT_CM:.0f} cm. Model includes {MOTOR_LAG_S:.2f} s motor lag "
                 f"and {SENSOR_DELAY_STEPS * DT:.1f} s sensor delay.",
                 fontsize=9, color="dimgray", loc="left")
    ax.set_xlim(0, DURATION)
    ax.grid(alpha=0.25)
    ax.legend(frameon=False, fontsize=9)
    ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig("controller-comparison.png")
    fig.savefig("controller-comparison.svg")
    print("Saved controller-comparison.png and controller-comparison.svg")


if __name__ == "__main__":
    main()
