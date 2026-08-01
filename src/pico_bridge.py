import sys
import select
import math
import time
import uasyncio as asyncio
from machine import Pin, I2C, PWM
import _thread



class Robot:
    # ======== BOT METRICS ===========
    FOOTPRINT_WIDTH       = 0.9306
    FOOTPRINT_LENGTH      = 2.5
    ENCODER_TICKS_TO_FEET = 0.005
    
class DriveCommand:
    STOP = 0
    FORWARD = 1
    BACKWARD = 2
    LEFT = 3
    RIGHT = 4


# ==========================================
# Synchronous KCBUS (Runs entirely on Core 1)
# ==========================================
# ==========================================
# Synchronous KCBUS (Runs entirely on Core 1)
# ==========================================
class KCBUS:
    def __init__(self, read_pins, write_pins, input_clk, output_clk, input_state_pin, output_state_pin):
        # Configure Pins
        self.read_pins = [Pin(p, Pin.IN) for p in read_pins]
        self.write_pins = [Pin(p, Pin.OUT, value=0) for p in write_pins]
        
        self.input_clk = Pin(input_clk, Pin.IN)
        self.input_state_pin = Pin(input_state_pin, Pin.IN)
        
        self.output_clk = Pin(output_clk, Pin.OUT, value=0)
        self.output_state_pin = Pin(output_state_pin, Pin.OUT, value=0)
        
        self.buffer = []
        self.buffer_max = 5
        
        # Inter-core communication variables
        self.write_queue = []
        self.lock = _thread.allocate_lock()

    def queue_write(self, data, bit_length):
        """Called by Core 0 to safely queue a write command for Core 1."""
        with self.lock:
            # Prevent memory overflow: cap the queue at 5 items.
            # If it's full, pop the oldest unwritten command before adding the new one.
            if len(self.write_queue) >= 5:
                self.write_queue.pop(0)
            self.write_queue.append((data, bit_length))

    def read(self):
        """Synchronous bit-banging read (runs on Core 1)"""
        data = 0
        prev_clock = self.input_clk.value()
        yields = 0

        while self.input_state_pin.value():
            curr_clock = self.input_clk.value()
            if curr_clock and not prev_clock:  # Rising edge
                for pin in reversed(self.read_pins):
                    data = (data << 1) | pin.value()
            
            prev_clock = curr_clock
            yields += 1
            if yields >= 100000:  # Timeout safety
                break  
        return data

    def write(self, data, bit_length):
        """Synchronous bit-banging write (runs on Core 1)"""
        remaining = bit_length
        try:
            clock_state = self.input_clk.value()
            prev_clock = clock_state
            timeout = 0
            
            while remaining > 0:
                self.output_state_pin.value(1)
                clock_state = self.input_clk.value()
                
                # Falling edge write
                if not clock_state and prev_clock:
                    for i, pin in enumerate(reversed(self.write_pins)):
                        bit_index = remaining - 1 - i
                        val = (data >> bit_index) & 0x01 if bit_index >= 0 else 0
                        pin.value(val)
                    remaining -= len(self.write_pins)
                    timeout = 0 # Reset timeout on a successful edge
                    
                prev_clock = clock_state
                timeout += 1
                
                # If the external clock is dead/disconnected, bail out to prevent a Core 1 lockup
                if timeout > 150000:
                    print("KCBUS Write Error: Clock timeout")
                    break 
                
            # Wait for final read
            timeout = 0
            while not self.input_clk.value() and timeout < 150000:
                timeout += 1
            self.output_state_pin.value(0)
            
        finally:
            timeout = 0
            while self.input_clk.value() and timeout < 150000:
                timeout += 1
            self.output_state_pin.value(0)
            for pin in self.write_pins:
                pin.value(0)

    def core1_task(self):
        """Main loop for Core 1."""
        while True:
            # 1. Process pending write requests
            write_cmd = None
            with self.lock:
                if self.write_queue:
                    write_cmd = self.write_queue.pop(0)
                    
            if write_cmd:
                self.write(write_cmd[0], write_cmd[1])
                time.sleep(0.05)
            

# ==========================================
# MPU6050 IMU Driver (I2C)
# ==========================================
class MPU6050:
    PWR_MGMT_1 = 0x6B
    ACCEL_XOUT_H = 0x3B

    def __init__(self, i2c, addr=None):
        self.i2c = i2c
        found = i2c.scan()
        if addr is None:
            for candidate in (0x68, 0x69):
                if candidate in found:
                    addr = candidate
                    break
        if addr is None or addr not in found:
            raise OSError(
                "MPU6050 not found on I2C bus (scan found: %s). "
                "Check wiring (SDA/SCL/VCC/GND), pull-up resistors, and AD0 address pin." % [hex(a) for a in found]
            )
        self.addr = addr
        self.i2c.writeto_mem(self.addr, self.PWR_MGMT_1, b'\x00')  # wake from sleep
        time.sleep_ms(100)
        self.accel_scale = 16384.0  # LSB per g, +/-2g range
        self.gyro_scale = 131.0     # LSB per deg/s, +/-250 dps range

    @staticmethod
    def _to_signed(val):
        if val >= 0x8000:
            val -= 0x10000
        return val

    def read_raw(self):
        data = self.i2c.readfrom_mem(self.addr, self.ACCEL_XOUT_H, 14)
        ax = self._to_signed((data[0] << 8) | data[1])
        ay = self._to_signed((data[2] << 8) | data[3])
        az = self._to_signed((data[4] << 8) | data[5])
        gx = self._to_signed((data[8] << 8) | data[9])
        gy = self._to_signed((data[10] << 8) | data[11])
        gz = self._to_signed((data[12] << 8) | data[13])
        return ax, ay, az, gx, gy, gz

    def read_scaled(self):
        """Returns (accel in g's, gyro in rad/s) tuples."""
        ax, ay, az, gx, gy, gz = self.read_raw()
        accel = (ax / self.accel_scale, ay / self.accel_scale, az / self.accel_scale)
        gyro_dps = (gx / self.gyro_scale, gy / self.gyro_scale, gz / self.gyro_scale)
        gyro_rad = (math.radians(gyro_dps[0]), math.radians(gyro_dps[1]), math.radians(gyro_dps[2]))
        return accel, gyro_rad

# ==========================================
# Madgwick AHRS (IMU-only, no magnetometer)
# ==========================================
class MadgwickAHRS:
    def __init__(self, sample_freq=100.0, beta=0.1):
        self.sample_freq = sample_freq
        self.beta = beta
        self.q0, self.q1, self.q2, self.q3 = 1.0, 0.0, 0.0, 0.0

    def update_imu(self, gx, gy, gz, ax, ay, az):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3

        qDot1 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qDot2 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qDot3 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qDot4 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        norm = math.sqrt(ax * ax + ay * ay + az * az)
        if norm > 0.0:
            ax /= norm
            ay /= norm
            az /= norm

            _2q0 = 2.0 * q0
            _2q1 = 2.0 * q1
            _2q2 = 2.0 * q2
            _2q3 = 2.0 * q3
            _4q0 = 4.0 * q0
            _4q1 = 4.0 * q1
            _4q2 = 4.0 * q2
            _8q1 = 8.0 * q1
            _8q2 = 8.0 * q2
            q0q0 = q0 * q0
            q1q1 = q1 * q1
            q2q2 = q2 * q2
            q3q3 = q3 * q3

            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az
            s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az
            s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay

            norm_s = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if norm_s > 0.0:
                s0 /= norm_s
                s1 /= norm_s
                s2 /= norm_s
                s3 /= norm_s

            qDot1 -= self.beta * s0
            qDot2 -= self.beta * s1
            qDot3 -= self.beta * s2
            qDot4 -= self.beta * s3

        dt = 1.0 / self.sample_freq
        q0 += qDot1 * dt
        q1 += qDot2 * dt
        q2 += qDot3 * dt
        q3 += qDot4 * dt

        norm_q = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
        self.q0 = q0 / norm_q
        self.q1 = q1 / norm_q
        self.q2 = q2 / norm_q
        self.q3 = q3 / norm_q

    def get_euler(self):
        """Returns (roll, pitch, yaw) in degrees."""
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        roll = math.atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q0 * q2 - q3 * q1))))
        yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

# ==========================================
# 3-Axis Camera Gimbal (servo control)
# ==========================================
class GimbalServo:
    def __init__(self, pin_num, freq=50, min_us=500, max_us=2500):
        self.pwm = PWM(Pin(pin_num))
        self.pwm.freq(freq)
        self.min_us = min_us
        self.max_us = max_us
        self.period_us = 1_000_000 / freq

    def set_angle(self, angle):
        angle = max(0.0, min(180.0, angle))
        pulse_us = self.min_us + (self.max_us - self.min_us) * (angle / 180.0)
        self.pwm.duty_u16(int(pulse_us * 65535 / self.period_us))

class Gimbal:
    def __init__(self, roll_pin=14, pan_pin=16, tilt_pin=17):
        self.roll = GimbalServo(roll_pin)
        self.pan = GimbalServo(pan_pin)
        self.camera_pan = 90
        self.tilt = GimbalServo(tilt_pin)
        self.roll.set_angle(90)
        self.pan.set_angle(90)
        self.tilt.set_angle(90)

    def stabilize(self, roll_deg, pitch_deg, yaw_deg):
        self.roll.set_angle(90 - roll_deg)
        self.tilt.set_angle(110 - pitch_deg)
        self.pan.set_angle(self.camera_pan)
    
    def set_camera_pan(self, camera_pan):
        self.camera_pan = camera_pan

async def gimbal_task(imu, ahrs, gimbal, rate_hz=50):
    period = 1.0 / rate_hz
    while True:
        accel, gyro = imu.read_scaled()
        ahrs.update_imu(gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2])
        roll, pitch, yaw = ahrs.get_euler()
        #print(f"yaw:{yaw}") # sendn the yaw to the rpi.
        gimbal.stabilize(roll, pitch, yaw)
        await asyncio.sleep(period)


# ==========================================
# Main MicroPython Routine (Core 0)
# ==========================================
async def main():
    bus = KCBUS(
        read_pins=[4, 5],
        write_pins=[10, 11],
        input_clk=13,
        output_clk=26,
        input_state_pin=27,
        output_state_pin=12
    )

    # Boot up Core 1 and hand it the KCBUS task
    _thread.start_new_thread(bus.core1_task, ())
    
    # Setup non-blocking reading from USB Serial (sys.stdin)
    poller = select.poll()
    poller.register(sys.stdin, select.POLLIN)

    i2c = I2C(0, scl=Pin(21), sda=Pin(20), freq=100000)
    print("I2C devices found:", [hex(a) for a in i2c.scan()])
    imu = MPU6050(i2c)
    ahrs = MadgwickAHRS(sample_freq=50.0, beta=0.1)
    gimbal = Gimbal(roll_pin=14, pan_pin=17, tilt_pin=16)
    asyncio.create_task(gimbal_task(imu, ahrs, gimbal, rate_hz=50))
    
    print("MicroPython KCBUS Ready. Core 0 running Web/IMU. Core 1 running Bus.")
    
    while True:
        # Instead of directly awaiting the bus on Core 0, we now safely queue commands
        # into Core 1's memory space and let the separate core handle the tight bit-banging.
        
        res = poller.poll(0)
        if not res:
            await asyncio.sleep(0)
            continue

        line = sys.stdin.readline().strip()
        print(line)
        if not line.startswith("W:"):
            # Expected format "W:speed,angle_rate,camera_pan,arm_state"
            await asyncio.sleep(0)
            continue
        try:
            parts = line[2:].split(",")
            speed = int(parts[0])
            angle_per_dist = int(parts[1])
            camera_pan = int(parts[2])
            arm_state = int(parts[3])
            
            bus.queue_write(speed, 8) # encode speeds in range [0,128)
            await asyncio.sleep_ms(50) # 0.02s gap
            bus.queue_write(angle_per_dist + 128, 8) # encode angle per distance in range [128,256)
            await asyncio.sleep_ms(50)
            gimbal.set_camera_pan(camera_pan)
            bus.queue_write(arm_state + 256, 10) # encode angle per distance in range [128,256)
            await asyncio.sleep_ms(50)
        except ValueError:
            pass
        
 
if __name__ == "__main__":
    asyncio.run(main())

