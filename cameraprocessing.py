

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
        #camera_config = self.picam.create_preview_configuration(main={"format": "XRGB8888", "size": (640, 480)})


        camera_config = self.picam.create_video_configuration(main={"size": (640, 480)})
        self.picam.configure(camera_config)

        self.latest_frame = None
        self.read_lock = threading.Lock()
        self.running = False
        self.latest_frame_time = None

    def start(self):
        self.picam.start()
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
        

'''
class CameraWebFeed:
    def __init__(self):
        # This acts as a single, shared image slot inside the server
        self.frame_to_send = None
        self.lock = threading.Lock()
        self.app = self.build_app()

    def update_frame(self, frame):
        """
        INPUT METHOD: Call this from anywhere outside this class 
        to inject the frame you want streamed to the web browser.
        """
        if frame is not None:
            with self.lock:
                # Store a reference to the image passed into the method
                self.frame_to_send = frame

    def generate_frames(self):
        """Passively consumes whatever image is currently inside the slot."""
        while True:
            with self.lock:
                frame = self.frame_to_send

            if frame is None:
                time.sleep(0.005) # Wait until an external source inputs an image
                continue

            # Compress whatever image array was input into the server
            success, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])    
            if not success:
                continue
            
            yield (b'--frame\r\n' 
                   b'Content-Type: image/jpeg\r\n\r\n' + buffer.tobytes() + b'\r\n')
            time.sleep(0.01)


    def build_app(self) -> FastAPI:
        app = FastAPI()

        @app.get("/video_feed")
        def video_feed():
            return StreamingResponse(self.generate_frames(), media_type="multipart/x-mixed-replace; boundary=frame")

        return app
    
    def start_server(self, host: str = "0.0.0.0", port: int = 8000):
        uvicorn.run(self.app, host=host, port=port)
    
    def start_server(self, host: str = "0.0.0.0", port: int = 8000):
        #Starting stream    
        uvicorn.run(self.app, host="0.0.0.0", port=8000)

'''

if __name__ == "__main__":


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