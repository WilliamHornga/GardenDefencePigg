import numpy as np
import time
import cv2
from ultralytics import YOLO
from filterpy.kalman import KalmanFilter
from scipy.optimize import linear_sum_assignment
#from predict import predict_single_image



class Aimbot():
    def __init__(self):
        self.targets = []
        self.model_weights = "detect/Turret_AI/run_1-5/weights/best.pt"
        self.model_weights = "detect/Turret_AI/run_1-5/weights/best_ncnn_model"

        self.active_tracks = []
        self.next_track_id = 0

        self.NN = False
        self.latestdetectiontime = time.perf_counter()
        self.latestdetection = [{'x':[0],
                                'y':[0],
                                'time':time.time()}]
        self.oldaim = {'yaw':0,
                       'pitch':0}
        
        self.activedetection = False
        self.latestframe = None
        self.oldframe = None
        self.sleep = True
        self.frame_size = {'width': 640,
                           'height':480}
        
        self.last_seen = None
        self.cameraFOV = {'vertical':48.8,
                          'horizontal':62.2,
                          'focallength':3.04}
        
        self.servoangles = {'bearing': 90,
                            'pitch': 90}
        
        
    
    def start(self):
        '''Initializes the yolo model'''
        self.model = self.model = YOLO(self.model_weights, task="detect")


    def sleepmode(self):
        '''Checking if there is movement in the frame and then wakes the system'''
        # Method should subtract old frame from new to detect changes
        if self.oldframe is None or self.latestframe is None:
            return False

        # resize to reduce work (adjust scale as needed)
        scale = 0.5
        old_small = cv2.resize(self.oldframe['frame'], (0, 0), fx=scale, fy=scale)
        new_small = cv2.resize(self.latestframe['frame'], (0, 0), fx=scale, fy=scale)

        # grayscale and blur to reduce noise
        old_gray = cv2.cvtColor(old_small, cv2.COLOR_BGR2GRAY)
        new_gray = cv2.cvtColor(new_small, cv2.COLOR_BGR2GRAY)
        diff = cv2.absdiff(old_gray, new_gray)
        diff = cv2.GaussianBlur(diff, (5, 5), 0)

        # threshold and dilate to join regions
        _, thresh = cv2.threshold(diff, 25, 255, cv2.THRESH_BINARY)
        thresh = cv2.dilate(thresh, None, iterations=2)

        # find contours and decide if motion (target) appeared
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        motion = any(cv2.contourArea(c) > 500 for c in contours)  # tune area threshold

        if motion:
            self.activedetection = True
            self.last_seen = time.time()
        else:
            # optionally disable after timeout
            if self.last_seen and (time.time() - self.last_seen) > 2.0:
                self.activedetection = False

        self.sleep = not motion
        print('motion', motion)
        return motion


    def object_detection_model(self):
        '''Applies the YOLO model to the latest frame and returns the detected objects'''
        
        # ensure 3 channels
        if self.latestframe['frame'].ndim == 2:
            frame = cv2.cvtColor(self.latestframe['frame'], cv2.COLOR_GRAY2BGR)
        elif self.latestframe['frame'].shape[2] == 4:
            try:
                frame = cv2.cvtColor(self.latestframe['frame'], cv2.COLOR_BGRA2BGR)
            except Exception:
                frame = frame[:, :, :3]  # drop alpha as fallback
        else:
            frame = self.latestframe['frame']


        self.latestdetectiontime = time.perf_counter()
        t = time.time()

        
        # detections = self.model(frame, conf=0.4, verbose=False)
        detections = self.model.track(frame, conf=0.2, persist=True, verbose=False)

        if len(detections[0].boxes) == 0:
            print("No detections found.")
            return []
        else:
            return detections

        
    def angle_to_pixel(self, delta_bearing, delta_pitch):
        '''Converts angles to pixel coordinates on the frame'''
        pixel_x = int((delta_bearing + (self.cameraFOV['horizontal'] / 2)) * (self.frame_size['width'] / self.cameraFOV['horizontal']))
        pixel_y = int((delta_pitch + (self.cameraFOV['vertical'] / 2)) * (self.frame_size['height'] / self.cameraFOV['vertical'])) 

        return pixel_x, pixel_y

    def pixel_to_angle(self, pixel_x, pixel_y):
        '''Converts pixel coordinates on the frame to angle relative center'''

        delta_bearing = (pixel_x / self.frame_size['width'] - 0.5) * self.cameraFOV['horizontal']
        delta_pitch = (pixel_y / self.frame_size['height'] - 0.5) * self.cameraFOV['vertical']

        horiz_offset = pixel_x - (self.frame_size['width'] / 2)
        vert_offset = pixel_y - (self.frame_size['height'] / 2)

        delta_bearing = np.degrees(np.arctan2(2 * horiz_offset * np.tan(np.radians(self.cameraFOV['horizontal'] / 2)),self.frame_size['width']))

        delta_pitch = np.degrees(np.arctan2(2 * vert_offset * np.tan(np.radians(self.cameraFOV['vertical'] / 2)), self.frame_size['height']))

        return delta_bearing, delta_pitch

    def global_angle(self, detections, servo_bearing=None, servo_pitch=None):
        # Calculates the platform relative angle to the target

        global_detections = []
        if detections:#[0].boxes:
            for detection in detections:
                x, y, w, h = detection.boxes.xywh.tolist()[0]  # Assuming one detection for simplicity
                each_global_detection = {}
                horiz_offset = x - (self.frame_size['width'] / 2)
                vert_offset = y - (self.frame_size['height'] / 2)
 
                each_global_detection["x"]= servo_bearing + np.degrees(
                    np.arctan2(2 * horiz_offset * np.tan(np.radians(self.cameraFOV['horizontal'] / 2)),
                               self.frame_size['width'])
                )
                each_global_detection["y"] = servo_pitch + np.degrees(
                    np.arctan2(2 * vert_offset * np.tan(np.radians(self.cameraFOV['vertical'] / 2)),
                               self.frame_size['height'])
                )
                global_detections.append(each_global_detection)
        return global_detections

    def select_target(self, global_detections):
        '''Selects target to track'''
        # Improve by increasing how the target is selected

        if not global_detections:
            return None

        # For now, just select the first detection as the target
        selected_target = global_detections[0]
        return selected_target
    

    def update_frame(self,frame):
        '''Store the latest frame and keep the previous one for motion detection.'''
        self.oldframe = self.latestframe
        self.latestframe = frame
 


class Target():
    def __init__(self, trackID, confidence=0):
        self.trackID = trackID
        self.coordinates = {'x':[],
                            'y':[]}
        self.velocity = {'dx':[],
                         'dy':[]}

        self.prednextcoordinates = {'x':None,
                                    'y':None}
        self.confidence = confidence
        self.detectiontime = []

    def pred_next_coordinates(self):
        if len(self.detectiontime) >= 2:
            dt = self.detectiontime[-1] - self.detectiontime[-2]
            if dt < 0.2:
                self.prednextcoordinates['x'] = self.coordinates['x'] + self.velocity['dx'][-1]*dt
                self.prednextcoordinates['y'] = self.coordinates['y'] + self.velocity['dy'][-1]*dt
            else:
                
                self.prednextcoordinates = {'x':None,
                                            'y':None}





if __name__ == '__main__':
    bot = Aimbot()
    frame = cv2.imread('testimage.jpg')
    print('run')
    bot.activedetection = True


    bot.update_frame(frame)