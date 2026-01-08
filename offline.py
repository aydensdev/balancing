from machine import reset, Pin, PWM # type: ignore
from MPU import MPU6050
import time
import math
import random

mpu = MPU6050(
    0,      # I2C0 Bus
    0, 1,   # SDA SCL @ GPI 0 and 1
    4, 3,   # Expected Gyro and Acc Noise
)


led = Pin("LED", Pin.OUT)
motor_pins = {
    "IN4": Pin(4, Pin.OUT),
    "IN3": Pin(8, Pin.OUT),
    "EN2": PWM(Pin(9)),
    "EN1": PWM(Pin(10)),
    "IN1": Pin(11, Pin.OUT),
    "IN2": Pin(12, Pin.OUT),
}
motor_pins["EN1"].freq(1000)
motor_pins["EN2"].freq(1000)
motor_discrepency = 0.994 # motor 2 is slightly stronger

# Boot sequence and variables

CURRENT_SHUTOFF_ANGLE = 60 # degrees
ANTI_WINDUP = 1000        # max integral term
minPWM = 25 # minimum power to overcome motor deadzone

missedReadings = 0
MAX_MISSED_READINGS = 6 # shut down after this many missed readings
#mpu.calibrate(1000)

LOG_FREQUENCY = 100      # Record data every x ticks
logFile = open(str(random.randint(10,99))+".csv", "a")
logCount = 0

killThread = False

# PID and motor control on seperate thread

def set_motor(left_speed, right_speed):
    # left_speed, right_speed: -100 to 100
    # Direction
    motor_pins["IN1"].value(left_speed > 0)
    motor_pins["IN2"].value(left_speed < 0)
    motor_pins["IN3"].value(right_speed > 0)
    motor_pins["IN4"].value(right_speed < 0)
    # Speed (convert to duty cycle 0-65535)

    right_speed *= motor_discrepency
    motor_pins["EN1"].duty_u16(int(min(abs(left_speed),100)/100*65535))
    motor_pins["EN2"].duty_u16(int(min(abs(right_speed),100)/100*65535))
    return

class PID:
    def __init__(self, kp, ki, kd, setpoint=0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.integral = 0
        self.last_error = 0

    def update(self, measurement, dt):
        error = self.setpoint - measurement
        self.integral += error * dt
        if(abs(self.integral) > ANTI_WINDUP):
            self.integral = ANTI_WINDUP * (1 if self.integral > 0 else -1)
        derivative = (error - self.last_error) / dt if dt > 0 else 0
        self.last_error = error
        return self.kp*error + self.ki*self.integral + self.kd*derivative

pid_roll = PID(kp=50, ki=0.0, kd=0.3, setpoint=2)


last_time = time.ticks_ms()/1000
alpha = 0.985
angle = 0.0

accel_buffer = [0,0,0]

while True:
    try:
        try:

            # Estimate roll & pitch using Kalman Filter
            # Dynamically change filter's reliance on accel angle based 
            # on magnitude of forces other than gravity present

            #rStart = time.ticks_us()
            G = mpu.read_gyro()
            raw_accel = mpu.calculate_acc_angles()
            accel_buffer.append(raw_accel)
            accel_buffer.pop(0)
            A = sum(accel_buffer)/len(accel_buffer)
            #print(G, A)
            #reading_dt = time.ticks_diff(time.ticks_us(),rStart)/10**6

            now = time.ticks_us()/10**6
            dt = now - last_time
            last_time = now

            angle = alpha * (angle + G * dt) + (1.0 - alpha) * A

            if (abs(angle) > CURRENT_SHUTOFF_ANGLE):
                print("(!) Angle too large, shutting down.", angle)
                killThread = True
                set_motor(0,0)
                Pin(25, Pin.OUT).value(1) # Set pin high to signal shutdown
                break

            pid_output = pid_roll.update(angle, dt)
            motor_power = -max(min(pid_output, 100), -100)

            if (0 < abs(motor_power) < minPWM):
                motor_power = minPWM * (1 if motor_power > 0 else -1)

            set_motor(motor_power, motor_power)
            #print(angle, motor_power)
        
        except OSError:
            missedReadings += 1
            print("(!) Missed Reading")

            if(missedReadings > MAX_MISSED_READINGS):
                reset()

        # Write to onboard logs & other debugging

        logCount = (logCount + 1) % LOG_FREQUENCY
        if logCount == 0: 
            print(1/dt)
            data = [time.ticks_ms()/1e3, angle, motor_power]
            # logFile.write(','.join(map(str,data))+'\n')
            # logFile.flush()

    except (KeyboardInterrupt, SystemExit):
        print("(!) Keyboard Interrupt received.")
        set_motor(0, 0)
        logFile.close()
        killThread = True
        break