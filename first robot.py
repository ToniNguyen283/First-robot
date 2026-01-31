from picamera.array import PiRGBArray
from picamera import PiCamera
import cv2
import numpy as np
import gpiozero
import time

#How to set up the camera?

camera = PiCamera()
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
camera.resolution = (IMAGE_WIDTH, IMAGE_HEIGHT)
camera.framerate = 32
rawCapture = PiRGBArray(camera, size=(IMAGE_WIDTH, IMAGE_HEIGHT))

CENTER_X = IMAGE_WIDTH / 2
MIN_AREA = 250
MAX_AREA = 100000

HUE_VAL = 28
lower_color = np.array([HUE_VAL-10, 100, 100])
upper_color = np.array([HUE_VAL+10, 255, 255])

#How to set up the pins for the robots
robot = gpiozero.Robot(left=(17,18), right=(27,22))
FORWARD_SPEED = 0.3
TURN_SPEED = 0.25

#How to set up Ultrasonic sensors?
TRIG = 23
ECHO = 24
trigger = gpiozero.OutputDevice(TRIG)
echo = gpiozero.DigitalInputDevice(ECHO)

def get_distance(timeout=0.02):
    trigger.on()
    time.sleep(0.00001)
    trigger.off()

    start_time = time.time()

    while not echo.is_active:
        if time.time() - start_time > timeout:
            return None
        pulse_start = time.time()

    while echo.is_active:
        if time.time() - pulse_start > timeout:
            return None
        pulse_end = time.time()

    return round(34300 * (pulse_end - pulse_start) / 2, 1)

#How to set up the pins for the infared sensors?
left_line = gpiozero.DigitalInputDevice(9)
right_line = gpiozero.DigitalInputDevice(11)

#main loop
for frame in camera.capture_continuous(rawCapture, format="bgr", use_video_port=True):

    image = frame.array
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower_color, upper_color)

    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

    object_area = 0
    object_x = None

    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        area = w * h
        cx = x + w / 2
        if area > object_area:
            object_area = area
            object_x = cx

    #sensors reading
    distance = get_distance()

    #obstacle avoid
    if distance is not None and distance <= 15:
        robot.right(0.35)
        print("Avoiding obstacle")

    #camera tracking
    elif object_x is not None and MIN_AREA < object_area < MAX_AREA:
        if object_x > CENTER_X + IMAGE_WIDTH / 3:
            robot.right(TURN_SPEED)
            print("Tracking target: right")
        elif object_x < CENTER_X - IMAGE_WIDTH / 3:
            robot.left(TURN_SPEED)
            print("Tracking target: left")
        else:
            robot.forward(FORWARD_SPEED)
            print("Tracking target: forward")

    #line following
    else:
        left = left_line.is_active
        right = right_line.is_active

        if left and right:
            robot.forward(0.25)
            print("Line: forward")
        elif not left and right:
            robot.right(0.25)
            print("Line: right")
        elif left and not right:
            robot.left(0.25)
            print("Line: left")
        else:
            robot.stop()
            print("Line lost")

    rawCapture.truncate(0)