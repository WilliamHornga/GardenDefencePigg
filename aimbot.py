import numpy as np
import time
import cv2
from filterpy.kalman import KalmanFilter
from scipy.optimize import linear_sum_assignment



class Aimbot():
    def __init__(self):
        self.targets = []

        self.active_tracks = []
        self.next_track_id = 0

        self.NN = False
        self.latestdetection = [{'x':[0],
                                'y':[0],
                                'time':False}]
        self.oldaim = {'yaw':0,
                       'pitch':0}
        self.model = None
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
        # 1. Load the network
        net = cv2.dnn.readNetFromDarknet("yolov4-tiny.cfg", "yolov4-tiny.weights")

        # 2. Configure the model wrapper
        self.model = cv2.dnn_DetectionModel(net)
        self.model.setInputParams(scale=1/255.0, size=(416, 416), swapRB=True)


    def sleepmode(self):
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
        

    def object_detection(self):
        detections = self.object_detection_model()
 
        # Changed: removed call to the old add_detections()/self.targets system.
        # Detections are now converted into [pan, tilt] pairs and fed into the
        # Kalman-filter-based tracker (update_tracker) instead.
        global_detections = [[d['x'], d['y']] for d in detections]
        confirmed_tracks = self.update_tracker(global_detections)
        return confirmed_tracks


    def object_detection_model(self):
        # Takes frame and sends x,y coordinates

        print('detection_test')
        print("frame.shape, dtype:", self.latestframe['frame'].shape, self.latestframe['frame'].dtype)



        # ensure 3 channels
        if self.latestframe['frame'].ndim == 2:
            frame = cv2.cvtColor(self.latestframe['frame'], cv2.COLOR_GRAY2BGR)
        elif self.latestframe['frame'].shape[2] == 4:
            try:
                frame = cv2.cvtColor(self.latestframe['frame'], cv2.COLOR_BGRA2BGR)
            except Exception:
                frame = frame[:, :, :3]  # drop alpha as fallback


        time_latestdetection = time.time()
        class_ids, scores, boxes = self.model.detect(frame, confThreshold=0.01, nmsThreshold=0.4)

        print(f"Found {len(class_ids)} objects!")

        # Loop through the results
        for (class_id, score, box) in zip(class_ids, scores, boxes):
            x, y, w, h = box
            
            # Calculate center for your pan/tilt servos
            x_center = x + (w / 2)
            y_center = y + (h / 2)
            
            print(f"Class: {class_id}, Confidence: {score:.2f}, Center: ({x_center}, {y_center})")
            # Example YOLO output (mocked for testing)
            # Each detection is a dict with x, y coordinates and a class label

            detections.append({'x': x_center, 'y': y_center, 'class': class_id, 'confidence': score, 'time':time_latestdetection})
            

        detections = self.global_angle(detections)


        return detections


    def global_angle(self, detections):
        # Calculates the platform relative angle to the target
        if detections:
            # Fixed: np.arctan2 requires two arguments (y, x), only one was passed before.
            # Fixed: cameraFOV values are in degrees, but np.tan expects radians -> added np.radians().
            # These are geometric assumptions based on your original formula's intent
            # (angle offset from pixel offset via focal-plane trig) - please double check
            # against your camera's actual FOV model before relying on this for aiming.
            for detection in detections:
                horiz_offset = detection['x'] - (self.frame_size['width'] / 2)
                vert_offset = detection['y'] - (self.frame_size['height'] / 2)
 
                detection['x'] = self.servoangles['bearing'] + np.degrees(
                    np.arctan2(2 * horiz_offset * np.tan(np.radians(self.cameraFOV['horizontal'] / 2)),
                               self.frame_size['width'])
                )
                detection['y'] = self.servoangles['pitch'] + np.degrees(
                    np.arctan2(2 * vert_offset * np.tan(np.radians(self.cameraFOV['vertical'] / 2)),
                               self.frame_size['height'])
                )
 
            # Fixed: detections is a list of dicts, not a dict - detections['x'] would raise TypeError.
            print([d['x'] for d in detections])
        return detections


    def update_frame(self,frame):
        self.oldframe = self.latestframe
        self.latestframe = frame

    def get_servo_angles(self, bearing, pitch):
        self.servoangles['bearing'] = bearing
        self.servoangles['pitch'] = pitch


    def create_new_filter(self, initial_angles, dt=0.33):
        """Skapar och konfigurerar ett nytt KalmanFilter-objekt för globala vinklar."""
        # Statvektor x: [pan, tilt, pan_velocity, tilt_velocity]
        kf = KalmanFilter(dim_x=4, dim_z=2)
        kf.x = np.array([[initial_angles[0]], [initial_angles[1]], [0.0], [0.0]])
 
        # Dynamikmatris (F): vinkel = vinkel + hastighet * dt
        kf.F = np.array([[1.0, 0.0,  dt, 0.0],
                        [0.0, 1.0, 0.0,  dt],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0]])
 
        # Mätmatris (H): Vi mäter bara positionerna [pan, tilt]
        kf.H = np.array([[1.0, 0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0]])
 
        kf.P *= 10.0                # Initial osäkerhet
        kf.R = np.eye(2) * 0.3      # Mätbrus (justera efter YOLO/servo-precision)
        kf.Q = np.eye(2) * 0.1      # Processbrus (hur mycket objektet kan accelerera)
        return kf
 
    def update_tracker(self, global_detections, dt=0.33, dist_threshold=5.0, min_hits=3, max_age=3):
        """
        Uppdaterar alla spår med nya globala detektioner.
        Filtrerar bort YOLO-brus genom att kräva 'min_hits' innan ett ID bekräftas.
        """
        # Changed: removed "global active_tracks, next_track_id" - these referred to
        # variables that were never defined anywhere (would've raised NameError).
        # Now using self.active_tracks / self.next_track_id, set up in __init__.
 
        # --- STEG 1: Prediktera (Kör alla filter ett steg framåt i tiden) ---
        predictions = []
        for track in self.active_tracks:
            track['kf'].predict()
            track['age'] += 1
            track['time_since_update'] += 1
            predictions.append(track['kf'].x[:2].flatten())  # Hämta förutspådd [pan, tilt]
 
        assigned_tracks = set()
        assigned_detections = set()
 
        # --- STEG 2: Datamatchning (Ungerska algoritmen + Gating) ---
        if len(self.active_tracks) > 0 and len(global_detections) > 0:
            # Bygg kostnadsmatris baserat på vinkelavstånd i grader
            cost_matrix = np.zeros((len(predictions), len(global_detections)))
            for i, pred in enumerate(predictions):
                for j, det in enumerate(global_detections):
                    cost_matrix[i, j] = np.linalg.norm(pred - np.array(det))
 
            # Hitta bästa matematiska matchningarna
            track_indices, det_indices = linear_sum_assignment(cost_matrix)
 
            for t_idx, d_idx in zip(track_indices, det_indices):
                # GATING: Sortera bort matchningar som är för långt ifrån varandra
                if cost_matrix[t_idx, d_idx] < dist_threshold:
                    assigned_tracks.add(t_idx)
                    assigned_detections.add(d_idx)
 
                    # Uppdatera det matchade spåret med den nya YOLO-detektionen
                    track = self.active_tracks[t_idx]
                    track['kf'].update(np.array(global_detections[d_idx]))
                    track['time_since_update'] = 0
                    track['hits'] += 1
 
                    # Om vi har sett objektet tillräckligt många gånger blir det bekräftat
                    if track['state'] == 'tentative' and track['hits'] >= min_hits:
                        track['state'] = 'confirmed'
 
        # --- STEG 3: Hantera YOLO-brus (Ta bort missade preliminära spår) ---
        for i, track in enumerate(self.active_tracks):
            if i not in assigned_tracks and track['state'] == 'tentative':
                # Om ett osäkert YOLO-spår missar en bildruta, tvinga bort det direkt
                track['time_since_update'] = max_age + 1
 
        # --- STEG 4: Skapa nya (tentative) spår för omatchade detektioner ---
        for j, det in enumerate(global_detections):
            if j not in assigned_detections:
                new_kf = self.create_new_filter(det, dt)
                self.active_tracks.append({
                    'id': self.next_track_id,
                    'kf': new_kf,
                    'state': 'tentative',
                    'hits': 1,
                    'age': 1,
                    'time_since_update': 0
                })
                self.next_track_id += 1
 
        # --- STEG 5: Städa databasen från gamla spår ---
        self.active_tracks = [t for t in self.active_tracks if t['time_since_update'] <= max_age]
 
        # --- STEG 6: Returnera endast stabila, bekräftade spår ---
        confirmed_outputs = []
        for track in self.active_tracks:
            # Vi returnerar bara spåret om det är bekräftat och uppdaterades JUST NU
            if track['state'] == 'confirmed' and track['time_since_update'] == 0:
                pos = track['kf'].x[:2].flatten()   # [global_pan, global_tilt]
                vel = track['kf'].x[2:].flatten()   # [pan_velocity, tilt_velocity]
 
                confirmed_outputs.append({
                    'id': track['id'],
                    'angles': pos.tolist(),
                    'velocity': vel.tolist()
                })
 
        return confirmed_outputs
 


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


    def update_target(self, latestdetection):
        # Adds latest detection to the target, calculates a new confidence from the new detection. Kalman filter used combining YOLO and previous detections
        self.confidence = self.confidence



if __name__ == '__main__':
    bot = Aimbot()
    frame = cv2.imread('testimage.jpg')
    print('run')
    bot.activedetection = True


    bot.update(frame)