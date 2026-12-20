
import time
import numpy as np
from gpiozero import LED
from adafruit_servokit import ServoKit




class Servos():
    def __init__(self):
        self.kit = ServoKit(channels=16)
        self.servo_bearing = 90
        self.servo_pitch = 90


    def start(self):
        self.kit.servo[0].set_pulse_width_range(500,2500)
        self.kit.servo[0].angle = self.servo_bearing

        self.kit.servo[1].set_pulse_width_range(500,2500)
        self.kit.servo[1].angle = self.servo_pitch

    def update_servos(self, deltabearing, deltapitch):
        self.servo_bearing = float(np.clip(self.servo_bearing + deltabearing, 45, 135))
        self.servo_pitch = float(np.clip(self.servo_pitch + deltapitch, 45, 135))

        self.kit.servo[0].angle = self.servo_bearing
        self.kit.servo[1].angle = self.servo_pitch


    def set_servo_angles(self, bearing, pitch):
        '''Updates command to the servo control board'''
        self.servo_bearing = float(np.clip(bearing, 45, 135))
        self.servo_pitch = float(np.clip(pitch, 45, 135))
        self.kit.servo[0].angle = self.servo_bearing
        self.kit.servo[1].angle = self.servo_pitch


        
    def current_angles(self):
        return self.servo_bearing, self.servo_pitch

        

class Laser():
    def __init__(self):
        self.fire = False
        self.led = LED(17)

    def start(self):
        self.led.off()

    def activate(self):
        if self.fire:
            # Send on signal
            self.led.on()
        else:
            #Send off signal
            self.led.off()
            
