from machine import reset, Pin, PWM # type: ignore
from MPU import MPU6050
import time
import random
import network # type: ignore
import socket
import _thread
import rp2 # type: ignore

mpu = MPU6050(
    0,      # I2C0 Bus
    0, 1,   # SDA SCL @ GPI 0 and 1
    4, 3,   # Expected Gyro and Acc Noise
)

led = Pin("LED", Pin.OUT)
led.off()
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

ANGLE_ZERO = 1.2 # degrees
JOYSTICK_DEADZONE = 0.4
INPUT_STRENGTH = 1.2
STEER = 20
CURRENT_SHUTOFF_ANGLE = 40 # degrees
ANTI_WINDUP = 1000        # max integral term

missedReadings = 0
MAX_MISSED_READINGS = 6 # shut down after this many missed readings
#mpu.calibrate(1000)

LOG_FREQUENCY = 100      # Record data every x ticks
logFile = open(str(random.randint(10,99))+".csv", "a")
logCount = 0

#  use the network module to connect

def connect(ssid, password, country):
    rp2.country(country)
    
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(ssid, password)

    for i in range(12):
        if wlan.status() < 0 or wlan.status() >= 3:
            break
        print("(!) Connecting to or creating network... ("+str(i)+"s elapsed)", end='\r')
        time.sleep(1)

    if wlan.status() != 3:
        print(f'(!) Connecting to or creating network...  Failed ({wlan.status()}).     ')
        return False, ssid

    addr = wlan.ifconfig()[0]
    return [addr, ssid]

#  incase not able to print data, use internal LED
#  *always print before blinking to prevent delays

led = Pin("LED", Pin.OUT)
def blink(led, x):
    for i in range(x):
        led.on()
        time.sleep(0.1)
        led.off()
        time.sleep(0.1)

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

pid_roll = PID(kp=1.0, ki=0.0, kd=0.0, setpoint=ANGLE_ZERO)
minPWM = 25 # minimum power to overcome motor deadzone

last_time = time.ticks_ms()/1000
alpha = 0.985
angle = 0.0
isRunning = False
accel_buffer = [0,0,0]
gyro_buffer = [0,0,0,0,0,0]
turn = 0
prevG=0

# main thread (0) transmits sensor data

def core0_transmit():
    global transmission
    global isRunning
    global pid_roll
    global turn
    buffer = b''

    print("(!) Starting server...")
    addr, ssid = connect("SSID", "PASSWORD", "CA") # removed for upload
    print("(?) Open "+addr+" on a device connected to "+ssid+".")

    if not addr:
        blink(led, 3)
        raise SystemExit(0)

    print("(!) Connecting to or creating network...  Done!         ")
    blink(led, 2)
    addr = socket.getaddrinfo('0.0.0.0', 12345)[0][-1]
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(addr)
    s.listen(1)
    print('(?) Listening on', addr)
    conn, addr = s.accept()
    print('(?) Client connected from', addr)
    s.setblocking(False)
    
    time.sleep(1) # helps connection??
    isRunning = True
    
    while isRunning:
        try:
            data = conn.recv(1024)
            if not data:
                break
            # buffer += chunk 
            # while b'\n' in buffer:
            a, b = data.split(b'\n', 1)
            # if (len(b.decode())>0):
            #     a = b
            axes = eval(a.decode())
            try:
                pid_roll.setpoint = ANGLE_ZERO
                led.off()
                if(abs(axes[1]) > JOYSTICK_DEADZONE):
                    led.on()
                    pid_roll.setpoint += axes[1]*INPUT_STRENGTH
                if(abs(axes[0]) > JOYSTICK_DEADZONE):
                    turn = axes[0]*STEER
            except:
                pass
        except OSError:
            continue
        except KeyboardInterrupt:
            print("(!) Keyboard Interrupt received, killing server.")
            isRunning = False

    try:
        conn.close()
    except:
        pass
    try:
        s.close()
    except:
        pass
    print("(!) Stopped recieveing.")

thread2 = _thread.start_new_thread(core0_transmit, ())

while True:
    try:
        try:
            #rStart = time.ticks_us()
            G = mpu.read_gyro()
            gyro_buffer.append(G)
            gyro_buffer.pop(0)
            smoothG = sum(gyro_buffer)/len(gyro_buffer)

            accel_buffer.append(mpu.calculate_acc_angles())
            accel_buffer.pop(0)
            A = sum(accel_buffer)/len(accel_buffer)
            #print(G, A)
            #reading_dt = time.ticks_diff(time.ticks_us(),rStart)/10**6

            now = time.ticks_us()/10**6
            dt = now - last_time
            last_time = now

            angle = alpha * (angle + G * dt) + (1.0 - alpha) * A

            pid_output = 57*pid_roll.update(angle, dt)

            derivative = (prevG - smoothG) / dt if (0 < dt) else 0
            prevG = smoothG
            pid_output += 0.01*derivative

            motor_power = -max(min(pid_output, 100), -100)

            if (0 < abs(motor_power) < minPWM):
                motor_power = minPWM * (1 if motor_power > 0 else -1)

            if (abs(angle) < CURRENT_SHUTOFF_ANGLE):
                turn = 0
                set_motor(motor_power-turn, motor_power+turn)
            else:
                set_motor(0,0)
            
        except OSError:
            missedReadings += 1
            print("(!) Missed Reading")

            if(missedReadings > MAX_MISSED_READINGS):
                reset()

        # Write to onboard logs & other debugging

        logCount = (logCount + 1) % LOG_FREQUENCY
        if logCount == 0: 
            #print("ticks", 1/dt)
            data = [time.ticks_ms()/1e3, angle, motor_power]
            # logFile.write(','.join(map(str,data))+'\n')
            # logFile.flush()

    except (KeyboardInterrupt, SystemExit):
        print("(!) Keyboard Interrupt received.")
        break

killThread = True
set_motor(0,0)
logFile.close()
print("(!) Program ended.")