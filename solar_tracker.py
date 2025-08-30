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
AZIMUTH_RIGHT = 4700  # slow left (decrease for faster)
AZIMUTH_LEFT = 5130 # slow right (increase for faster)

# Threshold for LDR difference to trigger movement
THRESHOLD = 1000

def clamp(val, min_val, max_val):
    return max(min(val, max_val), min_val)

try:
    while True:
        # Read LDR values
        val_top = ldr_top.read_u16()
        val_left = ldr_left.read_u16()
        val_right = ldr_right.read_u16()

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


        # Vertical adjustment (Elevation, position control)
        avg_lr = (val_left + val_right) // 2
        if abs(val_top - avg_lr) > THRESHOLD:
            if val_top < avg_lr:
                # LDR1 sees more light, tilt up
                elevation_pos += 5
            elif val_top > avg_lr:
                # LDR1 sees less light, tilt down
                elevation_pos -= 5

        # Clamp elevation position
        elevation_pos = clamp(elevation_pos, ELEVATION_MIN, ELEVATION_MAX)
        servo_elevation.duty_u16(elevation_pos)

        print("Top:", val_top, "Left:", val_left, "Right:", val_right,
              "Azimuth PWM:", azimuth_velocity, "Elevation:", elevation_pos)
        sleep(0.005)
        
# Uncomment the following lines to test servo movement without LDR input
# try:
#     while True:
#         servo_azimuth.duty_u16(4700)

except KeyboardInterrupt:
    print("Stopped by user")
    servo_azimuth.duty_u16(AZIMUTH_STOP)
    servo_azimuth.deinit()
    servo_elevation.deinit()