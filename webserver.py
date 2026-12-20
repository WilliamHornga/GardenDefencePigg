'''

import cv2
import time
import threading
from flask import Flask, Response, request, jsonify, render_template

class CameraWebFeed:
    def __init__(self):
        self.frame_to_send = None
        self.lock = threading.Lock()
        self.app = self.build_app()
        self.joystick_data = {'x': 0,
                                'y':0}
        self.button_states = {'fire': False, 'autonomous': True}
        self.cond = threading.Condition()
        self.jpeg = None
        self.frame_id = 0

    def update_frame(self, frame):
        if frame is None:
            return
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        with self.cond:
            self.jpeg = buf.tobytes()
            self.frame_id += 1
            self.cond.notify_all()

    def generate_frames(self):
        last_id = -1
        while True:
            with self.cond:
                self.cond.wait_for(lambda: self.frame_id != last_id, timeout=2)
                if self.frame_id == last_id:
                    continue
                last_id = self.frame_id
                jpeg = self.jpeg
            yield (b'--frame\r\n'
                b'Content-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n')
               
    def get_button_states(self):
        return self.button_states
    

    def build_app(self):
        app = Flask(__name__, template_folder='templates', static_folder='static')

        @app.route('/')
        def index():
            return render_template('index.html')
        

        @app.route('/video_feed')
        def video_feed():
            return Response(self.generate_frames(),
                            mimetype='multipart/x-mixed-replace; boundary=frame')

        @app.route('/joystick', methods=['POST'])
        def joystick():
            data = request.get_json()
            if data:
                print('yes')
                self.joystick_data['x'] = data.get('x', 0)
                self.joystick_data['y'] = data.get('y', 0)
                return jsonify({"status": "success"}), 200
            return jsonify({"status": "error", "message": "Invalid data"}), 400

        @app.route('/fire', methods=['POST'])
        def fire():
            data = request.get_json()
            if data and 'fire' in data:
                self.button_states['fire'] = bool(data['fire'])
                return jsonify({"status": "success"}), 200
            return jsonify({"status": "error"}), 400

        @app.route('/mode', methods=['POST'])
        def mode():
            data = request.get_json()
            if data and 'autonomous' in data:
                self.button_states['autonomous'] = bool(data['autonomous'])
                return jsonify({"status": "success"}), 200
            return jsonify({"status": "error"}), 400
        
        return app

    def get_joystick_values(self):
        if self.joystick_data:
            return self.joystick_data 
        else:
            pass


    def start_server(self, host="0.0.0.0", port=8000):
        self.app.run(host=host, port=port, threaded=True)

'''



import cv2
import time
import threading
from flask import Flask, Response, request, jsonify, render_template

class CameraWebFeed:
    def __init__(self):
        self.frame_to_send = None
        self.lock = threading.Lock()  # Used for dictionary thread-safety
        self.app = self.build_app()
        self.joystick_data = {'x': 0, 'y': 0}
        self.button_states = {'fire': False, 'autonomous': True}
        self.cond = threading.Condition()
        self.jpeg = None
        self.frame_id = 0

    def update_frame(self, frame):
        if frame is None:
            return
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        with self.cond:
            self.jpeg = buf.tobytes()
            self.frame_id += 1
            self.cond.notify_all()

    def generate_frames(self):
        last_id = -1
        while True:
            with self.cond:
                success = self.cond.wait_for(lambda: self.frame_id != last_id, timeout=2.0)
                if not success or self.frame_id == last_id:
                    continue  
                last_id = self.frame_id
                jpeg = self.jpeg
            
            try:
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n')
            except GeneratorExit:
                # Client disconnected cleanly
                break
            except Exception:
                # Network dropped abruptly (e.g. Wi-Fi loss)
                break
               
    def get_button_states(self):
        """Thread-safe getter returning a copy."""
        with self.lock:
            return self.button_states.copy()
    
    def get_joystick_values(self):
        """Thread-safe getter returning a copy."""
        with self.lock:
            return self.joystick_data.copy()

    def build_app(self):
        app = Flask(__name__, template_folder='templates', static_folder='static')

        @app.route('/')
        def index():
            return render_template('index.html')

        @app.route('/video_feed')
        def video_feed():
            return Response(self.generate_frames(),
                            mimetype='multipart/x-mixed-replace; boundary=frame')

        @app.route('/joystick', methods=['POST'])
        def joystick():
            data = request.get_json()
            if data:
                with self.lock:
                    self.joystick_data['x'] = data.get('x', 0)
                    self.joystick_data['y'] = data.get('y', 0)
                return jsonify({"status": "success"}), 200
            return jsonify({"status": "error", "message": "Invalid data"}), 400

        @app.route('/fire', methods=['POST'])
        def fire():
            data = request.get_json()
            if data and 'fire' in data:
                with self.lock:
                    self.button_states['fire'] = bool(data['fire'])
                return jsonify({"status": "success"}), 200
            return jsonify({"status": "error"}), 400

        @app.route('/mode', methods=['POST'])
        def mode():
            data = request.get_json()
            if data and 'autonomous' in data:
                with self.lock:
                    self.button_states['autonomous'] = bool(data['autonomous'])
                return jsonify({"status": "success"}), 200
            return jsonify({"status": "error"}), 400
        
        return app

    def start_server(self, host="0.0.0.0", port=8000):
        self.app.run(host=host, port=port, threaded=True)
