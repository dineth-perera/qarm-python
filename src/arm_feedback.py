import numpy as np

# Channel maps
POS = [1000, 1001, 1002, 1003, 1004]     # Yaw, Shoulder, Elbow, Wrist, Gripper positions
VEL = [3000, 3001, 3002, 3003, 3004]     # Velocities
TEMP = [10000, 10001, 10002, 10003, 10004]  # Temperatures
PWM = [11000, 11001, 11002, 11003, 11004]   # PWM feedback
JOINTS = ["Yaw", "Shoulder", "Elbow", "Wrist", "Gripper"]

# --- Functions ---

def get_positions(card):
    buf = np.zeros(len(POS), dtype=np.float64)
    card.read_other(np.array(POS, dtype=np.uint32), len(POS), buf)
    return buf.tolist()  # return as Python list

def get_velocities(card):
    buf = np.zeros(len(VEL), dtype=np.float64)
    card.read_other(np.array(VEL, dtype=np.uint32), len(VEL), buf)
    return buf.tolist() # return as Python list

def get_temperatures(card):
    buf = np.zeros(len(TEMP), dtype=np.float64)
    card.read_other(np.array(TEMP, dtype=np.uint32), len(TEMP), buf)
    return buf.tolist() # return as Python list

def get_pwm(card):
    buf = np.zeros(len(PWM), dtype=np.float64)
    card.read_other(np.array(PWM, dtype=np.uint32), len(PWM), buf)
    return buf.tolist() # return as Python list

def print_feedback(card):
    pos = get_positions(card)
    vel = get_velocities(card)
    tmp = get_temperatures(card)
    pwm = get_pwm(card)

    print("-" * 70)
    for i, name in enumerate(JOINTS):
        print(f"{name:9s} | Pos={pos[i]:6.3f} rad | Vel={vel[i]:6.3f} rad/s | "
              f"Temp={tmp[i]:6.2f} °C | PWM={pwm[i]:6.3f}")
    return pos, vel, tmp, pwm
