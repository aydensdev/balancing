from machine import I2C, Pin # type: ignore
import time
from math import atan, degrees, sqrt, atan2

class MPU6050:

    def __init__(self, busid, SDA, SCL, gNoise, aNoise):

        print("(?) MPU6050 Ready")

        self.PWR_MGMT_1 = 0x6B
        self.mpu6050_addr = 0x68

        # Automatically generated offsets

        self.offsetAccel = [0.0, 0.0, 0.0]
        self.offsetGyro = [0.0, 0.0, 0.0]

        self.i2c = I2C(busid, sda=Pin(SDA), scl=Pin(SCL))
        self.i2c.writeto_mem(self.mpu6050_addr, self.PWR_MGMT_1, b'\x01')

    def _read_raw_data_(self, addr):

        high = self.i2c.readfrom_mem(self.mpu6050_addr, addr, 1)
        low = self.i2c.readfrom_mem(self.mpu6050_addr, addr+1, 1)

        if not high[0] & 0x80: return high[0] << 8 | low[0]
        return -((high[0] ^ 255) << 8) | (low[0] ^ 255) + 1

    def read_acc(self, gravity):

        # raw data -> grams -> meters/s^2

        s = 9.8055/16384 

        # Subtracting manually obtained offsets & supplied gravity
        
        return (
            (self._read_raw_data_(0x3B)-651.3)  * s - gravity[0],
            (self._read_raw_data_(0x3D)-18.7)   * s - gravity[1],
            (self._read_raw_data_(0x3F)+1262.2) * s - gravity[2]
        )


    def read_gyro(self):
        return self._read_raw_data_(0x43)/131 - self.offsetGyro[0]

    def calculate_acc_angles(self):

        ax, ay, az = self.read_acc([0,0,0])#(0,0,0)
        
        # Gravity needs to be present in the readings to
        # calculate the angle, therefore [0,0,0] is provided

        # for i in range(3):
        #     acc_data = self.read_acc([0,0,0])
        #     ax += acc_data[0]/3
        #     ay += acc_data[1]/3
        #     az += acc_data[2]/3

        x_angles = degrees(atan2(az, sqrt(ax**2 + ay**2)))
        return x_angles

    def calibrate(self, samples):

        meanAX, meanAY, meanAZ = (0, 0, 0)
        meanGX, meanGY, meanGZ = (0, 0, 0)

        i = 0

        while i < 100+samples:

            ax, ay, az = self.read_acc([0,0,0])
            gx, gy, gz = self.read_gyro()

            # Discard first 100 readings

            if (i >= 100):
                meanAX += ax / samples
                meanAY += ay / samples
                meanAZ += az / samples
                meanGX += gx / samples
                meanGY += gy / samples
                meanGZ += gz / samples

            time.sleep(0.005) # 5ms
            i += 1

        self.offsetGyro = [meanGX, meanGY, meanGZ]
        print((meanAX, meanAY, meanAZ))