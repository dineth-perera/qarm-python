import time
import numpy as np

# --- Minimal PID ---
class PID:
    def __init__(self, Kp=0.002, Ki=0.0, Kd=0.0005, out_limit=0.15):
        self.Kp, self.Ki, self.Kd = Kp, Ki, Kd
        self._i = 0.0
        self._e_prev = 0.0
        self._t_prev = None
        self.out_limit = float(out_limit)  # max |delta| per update (rad)

    def reset(self):
        self._i = 0.0
        self._e_prev = 0.0
        self._t_prev = None

    def update(self, e):
        now = time.perf_counter()
        dt = (now - self._t_prev) if self._t_prev is not None else 0.01
        self._t_prev = now

        # PID terms
        self._i += e * dt
        d = (e - self._e_prev) / dt if dt > 0 else 0.0
        self._e_prev = e

        u = self.Kp * e + self.Ki * self._i + self.Kd * d
        print("control",self.Kp * e , self.Ki * self._i , self.Kd * d)
        return float(np.clip(u, -self.out_limit, self.out_limit)),self.Kd*d

# --- One PID for yaw, one for elbow ---
_yaw_pid   = PID(Kp=0.0090, Ki=0.000001, Kd=0.0005, out_limit=0.3)
_elbow_pid = PID(Kp=0.0022, Ki=0.0, Kd=0.0005, out_limit=0.20)

# Optional pixel->radian scaling (tune to your camera/field of view)
SX = .25  # radians per pixel for horizontal error -> yaw
SY = 3.0  # radians per pixel for vertical error   -> elbow

def control_from_pixels_yaw_elbow(err_x_px: float, err_y_px: float):
    """
    Inputs:
      err_x_px: object_x - image_center_x   (pixels)
      err_y_px: object_y - image_center_y   (pixels)
    Output:
      dict with *deltas* for joints you should add to current positions:
        { 'yaw': Δyaw_rad, 'elbow': Δelbow_rad }
    """
    # Map pixel error -> 'angle error' via simple scale (tune SX/SY if needed)
    e_yaw   =  SX * err_x_px          # right (+px) -> +yaw (adjust sign if needed)
    #e_elbow = -SY * err_y_px          # down  (+px) -> elbow down; invert if opposite

    d_yaw,kd   = _yaw_pid.update(e_yaw)
    #d_elbow = _elbow_pid.update(e_elbow)
    #print({"yaw": d_yaw, "elbow": d_elbow})

    return [d_yaw],kd#, d_elbow]

# pixel error from vision (e.g., object is +24 px right, -10 px up)

# deltas -> {'yaw': 0.0xx, 'elbow': 0.0yy} in radians

# Then do (pseudo):
# new_yaw   = clamp(yaw_now   + deltas['yaw'])
# new_elbow = clamp(elbow_now + deltas['elbow'])
# write_other([1000,1002], [new_yaw, new_elbow])
