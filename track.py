"""Hold the robot at a set distance from an object.

Usage:
    python track.py --mode pd --setpoint 20
    python track.py --mode deadband
    python track.py --mode bangbang

Press the limit switch or Ctrl+C to stop.
"""
import argparse
import time

from robot.controllers import DeadBand, make_controller
from robot.hardware import Robot

LOOP_SECONDS = 0.05   # 20 updates per second


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mode", choices=["bangbang", "deadband", "pd"], default="pd")
    parser.add_argument("--setpoint", type=float, default=20.0, help="target distance in cm")
    args = parser.parse_args()

    controller = make_controller(args.mode, args.setpoint)
    robot = Robot()
    robot.show(f"Mode: {args.mode}", f"Target {args.setpoint:.0f} cm")
    time.sleep(1)

    last = time.monotonic()
    try:
        while not robot.stop_pressed():
            now = time.monotonic()
            dt, last = now - last, now

            distance = robot.distance_cm()
            if distance is None:
                # Nothing in range: stop instead of charging forward at full speed.
                robot.stop()
                if hasattr(controller, "reset"):
                    controller.reset()
                robot.show("No object", "(> 2 m)")
            else:
                speed = controller.update(distance, dt)
                robot.drive(speed)
                error = distance - args.setpoint
                robot.show(f"Out: {speed:6.1f}", f"Err: {error:6.1f} cm")
                if isinstance(controller, DeadBand):
                    robot.status_led(controller.in_band(distance))

            time.sleep(max(0.0, LOOP_SECONDS - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        robot.show("Stopped")
        robot.close()


if __name__ == "__main__":
    main()
