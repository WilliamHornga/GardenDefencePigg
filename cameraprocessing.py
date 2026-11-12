

import cv2
import numpy as np
import time
import asyncio
import threading
from contextlib import asynccontextmanager
from picamera2 import Picamera2
from fastapi import FastAPI
from fastapi.responses import StreamingResponse
import uvicorn
from webserver import CameraWebFeed




class PiCameraStream:
    def __init__(self):
        self.picam = Picamera2()
        '''
        Test to import with lower resolution from the start
        camera_config = self.picam.create_video_configuration(
            main={"size": (640, 480), "format": "RGB888"},
            sensor={"output_size": (1640, 1232), "bit_depth": 10},
            controls={
                "FrameDurationLimits": (33333, 33333),
                "ExposureTime": 4000,   
                "AnalogueGain": 8.0,
            },
            buffer_count=4,
            queue=False,
        )

        '''
        camera_config = self.picam.create_video_configuration(
            main={"size": (640, 480), "format": "RGB888"},
            sensor={"output_size": (3280, 2464), "bit_depth": 10},
            controls={"FrameDurationLimits": (33333, 33333)},  # 10 fps
            buffer_count=2,
            queue=False,
        )
        



        self.picam.configure(camera_config)

        print('resolution', self.picam.camera_configuration()['sensor'])
        full_res = self.picam.sensor_resolution  # Dynamically fetches (3280, 2464)
        camera_config["controls"]["ScalerCrop"] = (0, 0, full_res[0], full_res[1])
        self.picam.set_controls(camera_config["controls"])

        self.latest_frame = None
        self.read_lock = threading.Lock()
        self.running = False
        self.latest_frame_time = None

    def start(self):
        self.picam.start()

        # Sleep to get the web started before it startes feeding images
        time.sleep(1)
        self.running = True
        self.thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.thread.start()
        print('Started')


    def capture_loop(self):
        while self.running:
            frame = self.picam.capture_array()
            
            with self.read_lock:
                timestamp = time.time()
                self.latest_frame_time = timestamp
                self.latest_frame = {'frame': frame,
                                     'time':timestamp}

            time.sleep(0.01)


    def get_frame(self):
        with self.read_lock:
            return self.latest_frame


    def stop(self):
        self.running = False
        self.picam.stop()
        print("Camera hardware shut off")
        