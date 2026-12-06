"""Run in Thonny with the GPIO10 shoulder servo uncoupled. Stop with Ctrl+C."""
from machine import Pin, PWM
from neopixel import NeoPixel
from time import sleep

CENTER_US = 1500
US_PER_DEGREE = 10  # Starting calibration from the CNCpainter controller.
FORWARD_US = CENTER_US + 15 * US_PER_DEGREE

led = NeoPixel(Pin(48), 1)
servo = PWM(Pin(10), freq=50, duty_u16=0)
try:
    servo.duty_ns(CENTER_US * 1000)
    sleep(2)
    while True:
        led[0] = (0, 0, 32)
        led.write()
        servo.duty_ns(FORWARD_US * 1000)
        print("Blue / forward:", servo.freq(), "Hz,", servo.duty_ns(), "ns")
        sleep(2)

        led[0] = (32, 0, 0)
        led.write()
        servo.duty_ns(CENTER_US * 1000)
        print("Red / return:", servo.freq(), "Hz,", servo.duty_ns(), "ns")
        sleep(2)
finally:
    servo.deinit()
    led[0] = (0, 0, 0)
    led.write()
