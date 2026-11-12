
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


        #print('Newangles',self.servo_bearing, self.servo_pitch)
        self.kit.servo[0].angle = self.servo_bearing
        self.kit.servo[1].angle = self.servo_pitch
        #time.sleep(0.2)  # Small delay to prevent drawing too many Amps!

    def set_servo_angles(self, bearing, pitch):
        self.servo_bearing = float(np.clip(bearing, 45, 135))
        self.servo_pitch = float(np.clip(pitch, 45, 135))
        #print('Newangles',self.servo_bearing, self.servo_pitch)
        self.kit.servo[0].angle = self.servo_bearing
        self.kit.servo[1].angle = self.servo_pitch
        #time.sleep(0.05)  # Small delay to prevent drawing too many Amps!

        
    def current_angles(self):
        return self.servo_bearing, self.servo_pitch

        

class Laser():
    def __init__(self):
        self.fire = False
        self.led = LED(17)

    def start(self):
        self.led.off()

    def activate(self):
        print('activates')
        print('fires ',self.fire)
        if self.fire:
            # Send on signal
            self.led.on()
        else:
            #Send off signal
            self.led.off()
            



if __name__ == "__main__":
    
    '''
    kit = ServoKit(channels=16)




    print("Moving Pan Servo (Channel 0) to center...")
    kit.servo[0].angle = 90
    time.sleep(2)

    print("Moving Tilt Servo (Channel 1) to center...")
    kit.servo[1].angle = 90
    time.sleep(2)

    print("Executing a smooth sweep test on Channel 0...")
    # Move smoothly from 0 to 180 degrees
    for i in range(0, 180, 2):
        kit.servo[0].angle = i
        time.sleep(0.02)  # Small delay to prevent drawing too many Amps!
        kit.servo[1].angle = i
        time.sleep(0.02)  # Small delay to prevent drawing too many Amps!

    # Return to center
    kit.servo[0].angle = 90


    kit.servo[1].angle = 90
    print("Test complete. Returning to safe position.")
    '''


'''

# 1. SERVO A (Physical Pin 32 -> BCM GPIO 12)
        # On the Pi 5 with our new config overlay, GPIO 12 is Channel 0, Chip 0
        self.servo_pan = HardwarePWM(pwm_channel=0, chip=0, hz=50)
        self.servo_pan.start(7.5) # Center position
        
        # 2. SERVO B (Physical Pin 33 -> BCM GPIO 13)
        # On the Pi 5 with our new config overlay, GPIO 13 is Channel 1, Chip 0
        self.servo_tilt = HardwarePWM(pwm_channel=1, chip=0, hz=50)
        self.servo_tilt.start(7.5) # Center position
        
        # 3. LASER INDUCTION (Physical Pin 3 -> BCM GPIO 2)
        self.laser = LED(2)
        self.laser.off() # Ensure system boots with target designator cold
        print("Hardware Registration Complete. Zero-Jitter Rails Engaged.")

        '''