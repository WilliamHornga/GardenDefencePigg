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
#from gpiozero import Servo
from gpiozero import LED
from time import sleep
import time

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
        self.latestframe_time = None

        self.autonomous_tracking = True
        self.controlspeed = 10
        


    def start(self):
        self.camerastream.start()
        self.Servos.start()
        self.Laser.start()
        self.Aimbot.start()
        self.Aimbot.get_servo_angles(self.Servos.servo_bearing,self.Servos.servo_pitch)

        # Threading
        tracking_thread = threading.Thread(target=self.control_loop, daemon=True)
        tracking_thread.start()

        # Initialize server
        print("Main Thread: Passing control to Uvicorn web server...")
        self.Webfeed.start_server(host="0.0.0.0", port=8000)

    def control_loop(self):
        target_dt = 0.05  # 20 Hz for frame push / joystick
        detect_interval = 0.3  # 3.3 Hz detection
        sleep_window = 5.0  # sleep mode duration
        wake_event = threading.Event()
        while True:
            t0 = time.perf_counter()


            joystick = self.Webfeed.get_joystick_values()
            print(joystick['x'])
            button_states = self.Webfeed.get_button_states()
            self.autonomous_tracking = bool(button_states['autonomous'])

            print(button_states['fire'], button_states['autonomous'])


            self.latestframe = self.camerastream.get_frame()
            self.push_frames()


            if wake_event.is_set():
                self.Aimbot.sleep = False
                wake_event.clear()

            if self.autonomous_tracking:
                print('Autonomous')
                self.Aimbot.get_servo_angles(self.Servos.servo_bearing,self.Servos.servo_pitch)
                self.Laser.fire = True
                self.Laser.activate()

                self.Aimbot.update_frame(self.latestframe)
                if self.Aimbot.sleep:
                    self.Aimbot.sleepmode()

                if not self.Aimbot.sleep:
                    if time.perf_counter() - self.Aimbot.latestdetection['time'] >= detect_interval:
                        print('Neural Network')

                        # Time since last object detection
                        # if object detection
                        self.Aimbot.object_detection()

                        #else:
                        # kalman filter

                else:
                    # If still sleepmode
                    time.sleep(5.0-(time.perf_counter() - t0))

            else:
                print('Manual')
                button_states = self.Webfeed.get_button_states()
                startfiretime = 0.0
                shoot = True
                # Fire a duration of time
                
                if button_states['fire']:
                    startfiretime = time.perf_counter()
                if time.perf_counter() - startfiretime < 1:
                    shoot = True
                else:
                    shoot = False
                
                # Manual control
                time.sleep(0.05)
                dt = float(time.perf_counter() - t0)
                print('dt', dt)
                dpitch = joystick['y']*self.controlspeed*dt
                dbearing = -joystick['x']*self.controlspeed*dt
                self.Servos.update_servos(dbearing, dpitch)
                self.Laser.fire = shoot
                self.Laser.activate()
                
                
            #self.Laser.fire = False
        
            

    def push_frames(self):
        if self.latestframe is not None:
            self.Webfeed.update_frame(self.latestframe['frame'])



if __name__ == "__main__":
    
    thesystem = System(PiCameraStream, CameraWebFeed, Servos, Laser, Aimbot)
    thesystem.start()
    
    #laser = Laser()
    #laser.start()


    '''
    try:
        while True:
            print("Tänder - Fysisk pinne 11 ska ge 3.3V")
            laser.fire = True
            laser.activate()
            sleep(4)
            
            print("Släcker - Fysisk pinne 11 ska ge 0V")
            laser.fire = False
            laser.activate()
            sleep(4)
    except KeyboardInterrupt:
        print("Test avslutat.")

    '''
    '''
    # 1. Initialize the assets
    camerastream = PiCameraStream()
    camerastream.start()

    webserver = CameraWebFeed()

    # 2. Wrap your 100-frame loop inside a worker function
    def frame_pusher_worker():
        print("Pusher Worker: Starting 100-frame injection sequence...")
        for i in range(100):
            frame = None
            while frame is None:
                frame = camerastream.get_frame()
                time.sleep(0.01)
            
            # Safely inject the frame into the passive server slot
            webserver.update_frame(frame)
            print(f"Pushed frame {i+1}/100 to server")
            
            time.sleep(0.1)
        
        print("Pusher Worker: 100 frames complete. Shutting down camera hardware.")
        camerastream.stop()

    # 3. Fire up the loop worker in the BACKGROUND
    # This thread will run independently while the main thread moves forward
    pusher_thread = threading.Thread(target=frame_pusher_worker, daemon=True)
    pusher_thread.start()

    # 4. FINALLY, launch the blocking web server on the main thread
    # The background thread will feed it images while this line handles the network
    print("Main Thread: Passing control to Uvicorn web server...")
    webserver.start_server(host="0.0.0.0", port=8000)
    '''