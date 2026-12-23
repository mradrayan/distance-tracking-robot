"""Raspberry Pi hardware: drive motors, ultrasonic sensor, LCD, buzzer, LED and stop switch.

Pin numbers use BCM numbering and match the robot's wiring.
"""
import RPi.GPIO as GPIO
from gpiozero import DistanceSensor
from RPLCD.i2c import CharLCD

# Drive motors (each wheel has a forward and a backward pin on the L298 H-bridge)
LEFT_FWD, LEFT_BCK = 5, 0
RIGHT_FWD, RIGHT_BCK = 6, 7

# Ultrasonic sensor (HC-SR04)
SONAR_TRIG, SONAR_ECHO = 23, 24
SONAR_MAX_M = 2.0          # readings past 2 m count as "no object"

# Other parts
BUZZER = 16
STATUS_LED = 19
STOP_SWITCH = 20           # limit switch, pressed = LOW (uses the internal pull-up)
LCD_ADDRESS = 0x27         # 16x2 LCD on the I2C bus

MOTOR_PWM_HZ = 50


class Robot:
    """Owns every hardware part and releases it on close()."""

    def __init__(self):
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        motor_pins = (LEFT_FWD, LEFT_BCK, RIGHT_FWD, RIGHT_BCK)
        for pin in motor_pins + (STATUS_LED,):
            GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(BUZZER, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(STOP_SWITCH, GPIO.IN, pull_up_down=GPIO.PUD_UP)

        self._pwm = {pin: GPIO.PWM(pin, MOTOR_PWM_HZ) for pin in motor_pins}
        for pwm in self._pwm.values():
            pwm.start(0)
        self._buzzer = GPIO.PWM(BUZZER, 1000)

        self.sonar = DistanceSensor(echo=SONAR_ECHO, trigger=SONAR_TRIG,
                                    max_distance=SONAR_MAX_M)
        self.lcd = CharLCD("PCF8574", LCD_ADDRESS, cols=16, rows=2)
        self.lcd.clear()

    # --- Sensing -----------------------------------------------------------
    def distance_cm(self):
        """Distance to the nearest object in cm, or None if nothing is in range."""
        metres = self.sonar.distance
        if metres >= SONAR_MAX_M * 0.95:
            return None
        return metres * 100.0

    def stop_pressed(self):
        return GPIO.input(STOP_SWITCH) == GPIO.LOW

    # --- Acting ------------------------------------------------------------
    def drive(self, speed):
        """Drive both wheels: -100 is full reverse, 100 is full forward."""
        speed = max(-100.0, min(100.0, speed))
        forward, backward = (speed, 0.0) if speed >= 0 else (0.0, -speed)
        for fwd_pin, bck_pin in ((LEFT_FWD, LEFT_BCK), (RIGHT_FWD, RIGHT_BCK)):
            self._pwm[fwd_pin].ChangeDutyCycle(forward)
            self._pwm[bck_pin].ChangeDutyCycle(backward)

    def stop(self):
        self.drive(0)

    def status_led(self, on):
        GPIO.output(STATUS_LED, GPIO.HIGH if on else GPIO.LOW)

    def beep(self, on, pitch_hz=1000):
        if on:
            self._buzzer.ChangeFrequency(pitch_hz)
            self._buzzer.start(50)
        else:
            self._buzzer.stop()

    def show(self, line1, line2=""):
        """Write two lines on the LCD, padded so old characters are cleared."""
        self.lcd.cursor_pos = (0, 0)
        self.lcd.write_string(line1[:16].ljust(16))
        self.lcd.cursor_pos = (1, 0)
        self.lcd.write_string(line2[:16].ljust(16))

    def close(self):
        self.stop()
        self.beep(False)
        for pwm in self._pwm.values():
            pwm.stop()
        self.lcd.clear()
        self.sonar.close()
        GPIO.cleanup()
