# Garden Defence Turret

An autonomous computer-vision pan-tilt garden defence system designed to detect, track, and deter deer in real time without manual intervention. Built on a Raspberry Pi 5 running real-time object detection, closed-loop servo control, and a local web interface for live telemetry and manual override.

**Full Demo Link:** **Lägg till Youtubelänken här sen**

## Key Specifications & Stack

| Category | Implementation |
| :--- | :--- |
| **Compute & OS** | [Raspberry Pi 5 (8 GB), Raspberry Pi OS (64-bit)] |
| **Vision & ML** | [Python, OpenCV, YOLOv8n / ONNX Runtime] |
| **Actuation & Hardware** | [2-DOF Pan-Tilt Gimbal, MG996R Servos, PCA9685 PWM Motor Driver, NoIR v2 Pi Camera] |
| **Control & UI** | [Flask Web Server, WebSockets / MJPEG Stream, PWM Control] |

---

## System Architecture

The code architecture is split up in 3 threads ensuring the different tasks run in parallell if one stops or is delayed. 

```text
+------------------------------------------------------------------------+
|                        SHARED THREAD-SAFE STATE                        |
|            target_xy | lock_state | mode | latest_jpeg_frame           |
+------------------------------------------------------------------------+
            ^                          |                        ^
            | writes detections        | reads desired          | reads/writes
            | & latest frame           | servo angles & mode    | UI & frames
            |                          v                        |
+-----------------------+  +-----------------------+  +------------------+
|  THREAD 1: VISION     |  |  THREAD 2: ACTUATION  |  |  MAIN / THREAD 3 |
|  (Camera + Inference) |  |  (Deterministic Loop) |  |  (Flask Web UI)  |
+-----------------------+  +-----------------------+  +------------------+
| 1. Grab camera frame  |  | 1. Poll selected      |  | 1. Serve control |
| 2. Run YOLO detector  |  |    target at fixed    |  |    dashboard     |
| 3. Determine tracked  |  |    rate               |  | 2. Stream MJPEG  |
|    target             |  | 2. Map px -> angles   |  |    video feed    |
| 4. Update state       |  | 3. Update servo PWM   |  | 3. Handle manual |
|                       |  |    signals            |  |    servo & laser |
+-----------------------+  +-----------------------+  +------------------+
```


'''text
+------------------------------------------------------------------------+
|                        SHARED THREAD-SAFE STATE                        |
|            target_xy | lock_state | mode | latest_jpeg_frame           |
+------------------------------------------------------------------------+
            ^                          |                        ^
            | writes detections        | reads desired          | reads/writes
            | & latest frame           | servoangles & mode     | UI & frames
            |                          v                        |
+-----------------------+  +-----------------------+  +------------------+
|  THREAD 1: VISION     |  |  THREAD 2: ACTUATION  |  |  MAIN / THREAD 3 |
|  (Camera + Inference) |  |  (Deterministic Loop) |  |  (Flask Web UI)  |
+-----------------------+  +-----------------------+  +------------------+
| 1. Grab camera frame  |  | 1. Poll selected      |  | 1. Serve control |
| 2. Run YOLO detector  |  |    targetat fixed rate|  |    dashboard     |
| 3. Determine tracked  |  | 2. Map px -> angles   |  | 2. Stream MJPEG  |
|    target             |  | 3. Update servo PWM   |  |    video feed    |
| 4. update state       |  |    signals            |  | 3. Handle manual |
|                       |  |                       |  |    servo & laser |
+-----------------------+  +-----------------------+  +------------------+
'''
