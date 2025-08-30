from machine import Pin, PWM, ADC
from time import sleep

# Servo setup (adjust pins as needed)
servo_azimuth = PWM(Pin(1))    # Horizontal (velocity control)
servo_elevation = PWM(Pin(0))  # Vertical (position control)
servo_azimuth.freq(50)
servo_elevation.freq(50)

# ADC setup for LDRs
ldr_right = ADC(26)
ldr_top = ADC(27)
ldr_left = ADC(28)

# Servo position limits (adjust for your servos)
ELEVATION_MIN = 4000
ELEVATION_MAX = 8000

# Start at center position for elevation
elevation_pos = 6000

# Azimuth PWM values for velocity control
AZIMUTH_STOP = 4915  # 0 velocity (neutral)
AZIMUTH_MIN = 4700   # min PWM value for azimuth
AZIMUTH_MAX = 5130   # max PWM value for azimuth
#AZIMUTH_MIN = 4915   # min PWM value for azimuth
#AZIMUTH_MAX = 4915   # max PWM value for azimuth

# Azimuth PWM values for velocity control
AZIMUTH_STOP = 4915  # 0 velocity (neutral)
AZIMUTH_RIGHT = 4700  # slow left (decrease for faster)
AZIMUTH_LEFT = 5130 # slow right (increase for faster)

# Threshold for LDR difference to trigger movement
THRESHOLD = 1000

def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

class PID:
    def __init__(self, kp, ki, kd, setpoint=0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.integral = 0
        self.last_error = 0

    def compute(self, measurement):
        error = self.setpoint - measurement
        self.integral += error
        derivative = error - self.last_error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.last_error = error
        return output

# PID parameters (tune as needed)
pid_azimuth = PID(kp=0.02, ki=0.0001, kd=0.01)
pid_elevation = PID(kp=0.002, ki=0.0001, kd=0.01)

try:
    while True:
        # Read LDR values
        val_top = ldr_top.read_u16()
        val_left = ldr_left.read_u16()
        val_right = ldr_right.read_u16()

        ## Azimuth PID: error is left-right difference
        #azimuth_error = val_left - val_right
        #azimuth_output = pid_azimuth.compute(azimuth_error)
        #azimuth_pwm = int(AZIMUTH_STOP + azimuth_output)
        #azimuth_pwm = clamp(azimuth_pwm, AZIMUTH_MIN, AZIMUTH_MAX)
        #servo_azimuth.duty_u16(azimuth_pwm)
        
        # Horizontal adjustment (Azimuth, velocity control)
        if abs(val_left - val_right) > THRESHOLD+4000:
            if val_left < val_right:
                # LDR2 sees more light, rotate left slowly
                azimuth_velocity = AZIMUTH_LEFT
                
            elif val_right < val_left:
                # LDR3 sees more light, rotate right slowly
                azimuth_velocity = AZIMUTH_RIGHT
        else:
            # Stop horizontal movement
            azimuth_velocity = AZIMUTH_STOP
        servo_azimuth.duty_u16(azimuth_velocity)

        # Elevation PID: error is top - average(left, right)
        avg_lr = (val_left + val_right) // 2
        elevation_error = val_top - avg_lr
        elevation_output = pid_elevation.compute(elevation_error)
        elevation_pos += int(elevation_output)
        elevation_pos = clamp(elevation_pos, ELEVATION_MIN, ELEVATION_MAX)
        servo_elevation.duty_u16(elevation_pos)

        print("Top:", val_top, "Left:", val_left, "Right:", val_right,
              "Azimuth PWM:", "azimuth_pwm", "Elevation:", elevation_pos, "Elevation Error:", elevation_error, "Azimuth Error:", "azimuth_error")
        sleep(0.01)

except KeyboardInterrupt:
    print("Stopped by user")
    servo_azimuth.duty_u16(AZIMUTH_STOP)
    servo_azimuth.deinit()
    servo_elevation.deinit()