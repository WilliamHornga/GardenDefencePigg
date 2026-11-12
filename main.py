import os
# Stop NCNN from probing the Pi's unstable Vulkan GPU drivers
os.environ["NCNN_VULKAN_DISABLE"] = "1"

# Stop YOLO/NCNN from maxing out all 4 cores and locking the Pi
os.environ["OMP_NUM_THREADS"] = "2" 
os.environ["MKL_NUM_THREADS"] = "2"

from turtle import color

import numpy as np
from webserver import CameraWebFeed
from cameraprocessing import PiCameraStream
from hardware import Servos, Laser
from aimbot import Aimbot
import cv2
import numpy as np
import time
import threading
from contextlib import asynccontextmanager
from picamera2 import Picamera2
from fastapi import FastAPI
from fastapi.responses import StreamingResponse
from gpiozero import LED
from time import sleep
import time
import matplotlib.pyplot as plt

"Pinouts used on the raspberry pi 5"
    #Servo yaw: GPIO 13 PWM1 pin 33
    #Servo pitch: GPIO 12 PWM0 pin 32
    #Camera: cam/disp 0
    #Laser: GPIO 2 pin 3



class System():
    def __init__(self, PiCameraStream, CameraWebFeed, Servos, Laser, Aimbot):
        self.Servos = Servos()
        self.Laser = Laser()
        self.camerastream = PiCameraStream()
        self.Webfeed = CameraWebFeed()
        self.Aimbot = Aimbot()
        self.latestframe = None
        self.is_running = True
        self.data_lock = threading.Lock()

        self.autonomous_tracking = False
        self.controlspeed = 50

        self.shared_aim_error = {"x": 0, "y": 0}

        self.time_history = []
        self.bearing_history = []
        self.pitch_history = []
        self.globalpositions_history = []
        self.run_start_time = time.perf_counter()

    def start(self):
        print("starting camera stream")
        self.camerastream.start()
        print("starting servos")
        self.Servos.start()
        print("starting laser")
        self.Laser.start()
        print("starting aimbot")
        self.Aimbot.start()

        # Control thread
        tracking_thread = threading.Thread(target=self._control_loop, daemon=True)
        tracking_thread.start()

        # Vision thread
        vision_thread = threading.Thread(target=self._vision_loop, daemon=True)
        vision_thread.start()

        # Initialize web server
        print("Main Thread: Passing control to Uvicorn web server...")
        self.Webfeed.start_server(host="0.0.0.0", port=8000)


    def _control_loop(self):
        # Thread 1: Control loop for servos and laser
        tstart = time.perf_counter()

        loop_frequency = 50.0  # Hz
        loop_interval = 1.0 / loop_frequency
        servo_movement_speed = 20.0  # degrees per second
        servo_movement_per_loop = servo_movement_speed * loop_interval  # degrees per loop iteration
        #wake_event = threading.Event()
        trigger_distance_autonomous = 2 # degrees
        kp = 0.5  # tune: fraction of the error to correct per loop
        deadband = 0.5  # degrees of aim error to tolerate
        aim_change_x = 0.0
        aim_change_y = 0.0

        while self.is_running:
            t0 = time.perf_counter()

            joystick = self.Webfeed.get_joystick_values()
            button_states = self.Webfeed.get_button_states()
            t1 = time.perf_counter()

            with self.data_lock:    
                self.autonomous_tracking = bool(button_states['autonomous'])
                self.laser_fire_button = bool(button_states['fire'])
                is_auto = self.autonomous_tracking
                fire_laser = self.laser_fire_button
                aim_error = self.shared_aim_error

            if np.abs(aim_error['x']) + np.abs(aim_error['y']) < trigger_distance_autonomous:
                fire_laser = True

            #aim_change_x = np.clip(aim_error["x"], -servo_movement_per_loop, servo_movement_per_loop)
            #aim_change_y = np.clip(aim_error["y"], -servo_movement_per_loop, servo_movement_per_loop)

            # Måste lista ut det med camera fördröjning på bilderna vilket kan orsaka overshooting!
            
            if np.abs(aim_error['x']) > deadband:
                aim_change_x = max(-servo_movement_per_loop,
                                    min(servo_movement_per_loop, kp * aim_error['x']))              
            else: 
                aim_change_x = 0.0

            if np.abs(aim_error['y']) > deadband:
                aim_change_y = max(-servo_movement_per_loop,
                                    min(servo_movement_per_loop, kp * aim_error['y']))
            else: 
                aim_change_y = 0.0


            #print('aimchange', aim_change_x, aim_change_y)

            t2 = time.perf_counter()
            self.Servos.update_servos(-aim_change_x, -aim_change_y)

            with self.data_lock:
                self.shared_aim_error["x"] -= aim_change_x
                self.shared_aim_error["y"] -= aim_change_y

            t3 = time.perf_counter()

            if not is_auto:
                self._handle_manual(t0, joystick, fire_laser)

            t4 = time.perf_counter()

            '''
            print('webfeed joystick', t1 - t0)
            print('selflock clip', t2-t1)
            print('update servos', t3-t2)
            print('ifmanual', t4-t3)
            elapsed_time = time.perf_counter() - t0
            sleep_time = max(0, loop_interval - elapsed_time)
            print('sleeptime', sleep_time)
            print('elapsed_time_control', elapsed_time)
            time.sleep(sleep_time)
            '''

            if t4-tstart > 60.0:
                self.is_running = False
                plt.figure(figsize=(12, 5))
                plt.plot(self.time_history, self.bearing_history, label='bearing delta')
                plt.plot(self.time_history, self.pitch_history, label='pitch delta')
                plt.xlabel('time (s)')
                plt.ylabel('servo delta')
                plt.legend()
                plt.grid(True)
                plt.savefig('servo_log.png', dpi=150)
                plt.close()   # important on a headless Pi, frees memory


    def _vision_loop(self):
        # Thread 2: Vision processing
        to = time.perf_counter()

        # Future implementation of KCF tracking between the YOLO detections to reduce CPU load
        #trackerKCF = cv2.TrackerKCF_create()

        # The interval for running the Yolo model
        iter_frame = 0
        yolo_interval = 5

        detect_interval = 0.2 # Time between YOLO detections
        sleep_window = 2.0  # sleep mode duration
        camera_latency = 0.065

        with self.data_lock:
            self.shared_frame = self.camerastream.get_frame()

        time.sleep(0.5)  # Allow camera to warm up

        while self.is_running:
            t0 = time.perf_counter()
            latestframe = self.camerastream.get_frame()

            with self.data_lock:
                is_auto = self.autonomous_tracking

            if is_auto:
                self._handle_autonomous(t0, latestframe, detect_interval, sleep_window)

            with self.data_lock:
                self.shared_frame = latestframe.copy()
            
            self.push_frames(latestframe)
            #time.sleep(0.2)

            elapsed_time = time.perf_counter() - t0

            print('elapsed_time_vision', elapsed_time)

            sleep_time = max(0, detect_interval - elapsed_time)
            print('sleeptime', sleep_time)
            print('elapsed_time_control', elapsed_time)
            time.sleep(sleep_time)
            print('vision loop time', time.perf_counter() - t0)


            
    def _handle_autonomous(self, t0, frame, detection_interval, sleep_window):
        # Method to handle autonomous tracking and aiming using the Aimbot class

        print('Autonomous')
        self.Laser.fire = False
        self.Laser.activate()
        self.Aimbot.update_frame(frame)
        
        print('Sleep mode:', self.Aimbot.sleep)
        if self.Aimbot.sleep:
            self.Aimbot.sleepmode()
            time.sleep(sleep_window-(time.perf_counter() - t0))
            return 0, 0, False

        # YOLO model detection
        detections = self.Aimbot.object_detection_model()

        # Adding bounding boxes and labels to the frame
        if detections:
            for detection in detections:    
                x, y, w, h = detection.boxes.xywh.tolist()[0]  # Assuming one detection for simplicity
                cv2.rectangle(frame['frame'], (int(x-w/2), int(y-h/2)), (int(x + w/2), int(y + h/2)), (0, 255, 0), 2)
                label = f"{detection.boxes.cls[0]}: {detection.boxes.conf[0]:.2f}"
                cv2.putText(frame['frame'], label, (int(x), int(y - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        
            selected_target = self.Aimbot.select_target(detections)
            x, y, w, h = selected_target.boxes.xywh.tolist()[0]
            is_visible = True
            delta_bearing, delta_pitch = self.Aimbot.pixel_to_angle(x, y)
            
            cv2.circle(frame['frame'], (int(x), int(y)), 5, (0, 0, 255), -1)

            if np.abs(delta_bearing) + np.abs(delta_pitch) < 2:
                pull_trigger = True
            else:
                pull_trigger = False

            with self.data_lock:
                self.shared_aim_error = {"x": delta_bearing, "y": delta_pitch}
                self.target_visible = is_visible
                self.shared_frame = frame.copy()
                self.laser_fire_button = pull_trigger


            self.time_history.append(time.perf_counter() - self.run_start_time)
            self.bearing_history.append(delta_bearing)
            self.pitch_history.append(delta_pitch)

        else:
            is_visible = False
            with self.data_lock:
                self.shared_aim_error = {"x": 0, "y": 0}
                self.target_visible = is_visible
                self.shared_frame = frame.copy()
                self.laser_fire_button = False

            
    def _handle_manual(self, t0, joystick, engage_target):
        # Method to handle manual control of the servos and laser using the joystick and buttons
        print('Manual')
        startfiretime = 0.0
        shoot = True
        # Fire a duration of time
        
        if engage_target:
            startfiretime = time.perf_counter()
        if time.perf_counter() - startfiretime < 1:
            shoot = True
        else:
            shoot = False
        
        # Manual control
        time.sleep(0.05)
        dt = float(time.perf_counter() - t0)
        #print('dt', dt)
        dpitch = joystick['y']*self.controlspeed*dt
        dbearing = -joystick['x']*self.controlspeed*dt
        self.Servos.update_servos(dbearing, dpitch)
        self.Laser.fire = shoot
        self.Laser.activate()


    def push_frames(self, frame):
        # Push the latest frame to web server
        if frame is not None:
            self.Webfeed.update_frame(frame['frame'])
        else:
            print("No frame to push to web feed.")



if __name__ == "__main__":
    
    thesystem = System(PiCameraStream, CameraWebFeed, Servos, Laser, Aimbot)
    thesystem.start()
