import pid_module
import ik_solver
import fk_solver
import yolo_object_detection as cam
import arm_feedback
import math
from quanser.hardware import Clock
import quanser.hardware as qh
import time
import logging
from array import array
from arm_actions import *
import numpy as np
import pyrealsense2 as rs
import arm_actions


pi=math.pi

def sleep(t):
    time.sleep(t)
logging.basicConfig(
    level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s"
)
logger = logging.getLogger(__name__)

class RSXYZ:
    def __init__(self, width=640, height=480, fps=30):
        self.W, self.H, self.FPS = width, height, fps

        # Start RGB + Depth streams
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, self.W, self.H, rs.format.z16, self.FPS)
        cfg.enable_stream(rs.stream.color, self.W, self.H, rs.format.bgr8, self.FPS)
        self.profile = self.pipeline.start(cfg)

        # Align depth -> color so pixels match
        self.align = rs.align(rs.stream.color)

        # Use COLOR intrinsics (since depth is aligned to color)
        color_stream = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        self.intr = color_stream.get_intrinsics()  # has fx, fy, ppx, ppy, etc.

    def close(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass

    def _median_z(self, depth_frame, u, v, k=1):
        """Median Z (m) over (2k+1)x(2k+1) window; k=0 => single pixel."""
        w, h = depth_frame.get_width(), depth_frame.get_height()
        u = int(np.clip(u, 0, w - 1))
        v = int(np.clip(v, 0, h - 1))
        if k <= 0:
            z = float(depth_frame.get_distance(u, v))
            return z if (z > 0 and np.isfinite(z)) else float("nan")
        zs = []
        for dy in range(-k, k + 1):
            for dx in range(-k, k + 1):
                uu = int(np.clip(u + dx, 0, w - 1))
                vv = int(np.clip(v + dy, 0, h - 1))
                z = depth_frame.get_distance(uu, vv)
                if z > 0 and np.isfinite(z):
                    zs.append(z)
        return float(np.median(zs)) if zs else float("nan")

    def xyz_at(self, u: int, v: int, median_k: int = 1):
        """
        Get (X, Y, Z) [meters] at pixel (u, v) in the RGB image.
        - median_k=1 uses a 3x3 median for Z to reduce noise (set 0 for single pixel)
        Returns: (X, Y, Z) in camera frame (+X right, +Y down, +Z forward). NaNs if invalid.
        """
        # Grab synchronized frames and align depth->color
        frames = self.pipeline.wait_for_frames()
        aligned = self.align.process(frames)
        depth = aligned.get_depth_frame()
        if not depth:
            return float("nan"), float("nan"), float("nan")

        # Get Z at/around the pixel (meters)
        Z = self._median_z(depth, u, v, k=median_k)
        if not (Z > 0 and np.isfinite(Z)):
            return float("nan"), float("nan"), float("nan")

        # Deproject to X,Y,Z in meters (distortion-aware)
        X, Y, Z = rs.rs2_deproject_pixel_to_point(self.intr, [int(u), int(v)], Z)
        return float(X), float(Y), float(Z)

# ----------- example usage -----------
cam.start_bg()                 # start once; keeps running

# call whenever you need
print(cam.get_loc_int())
print("cam working")

try:
    version = qh.HIL.get_version()
    logger.info(
        f"Quanser HIL Version: {version.major}.{version.minor}.{version.release} (Build {version.build})"
    )

    # Initialize hardware interface
    card = qh.HIL()
    card.open("qarm_usb", "0")
    logger.info("Hardware card connected successfully.")
    is_valid = card.is_valid()
    logger.info(f"Card validity: {is_valid}")

    if not is_valid:
        raise RuntimeError("Invalid hardware card detected.")
    
    #Start
    #rest(card,3)
    #zero(card,3)
    scanning_position(card,1)
    gripper_close(card,1)
    gripper_open(card,0)
    print(cam.get_loc_int())
    go=.8
    bk=0
    for x in range(10000):
        start=time.perf_counter()
        y,e=arm_feedback.get_positions(card)[:2]
        coorpx=cam.get_loc_int()
        print("pixel loc",coorpx)
        arm_actions.strobe(card, 1,0,0, 30, 30, .6, bicep_red=1.0)
        if coorpx==[]:
            
            print('cant see',y)
            #if -1<y<1 and :
            #    scanning_yaw_left(card,3)
            #    print("going left")
            if -2<y<-1:
                #scanning_yaw_zero(card,3)
                go=+.8
                print("going zero")
            elif 1<y<2:
                #scanning_yaw_right(card,3)
                go=-.8
                print("going right")
            y+=go
            plan = {
            "yaw": {"rad": y, "delay": 0}}
            #arm_actions.strobe(card, 1,0,0, 30, 30, .6, bicep_red=1.0) 
            move_with_plan(card, plan)
            
            #time.sleep(1)
            continue
        yy,kd=pid_module.control_from_pixels_yaw_elbow(coorpx[0],coorpx[1])
        yy=yy[0]
        print("y",round(y,2),round(yy,2))
        #print("e",round(e,2),round(ee,2))
        if abs(round(yy,2))==0 :
            yy=0
        #if abs(round(ee,2))==0 :
        #    ee=0
        plan = {
        "yaw": {"rad": round(y,2) + round(yy,2), "delay": 0}
        #"elbow": {"rad": round(e,2) + round(ee,2), "delay": 0.3}
        }
        #arm_feedback.get_velocities(card)
        move_with_plan(card, plan)
        print("-"*80)
        sleep(.1)
        print("kd",kd)
        if abs(coorpx[0])<15 and arm_feedback.get_velocities(card)[0]==0  and kd==0:
            break
        print("loop time",time.perf_counter() - start)
    arm_actions.solid(card,0,1,0,bicep_red=1)
    positions=arm_feedback.get_positions(card)
    cam = RSXYZ(width=640, height=480, fps=30)
    try:
        # Example: center of the RGB image
        u, v = coorpx[2:]
        X, Y, Z = cam.xyz_at(u, v, median_k=1)
        print("xyz",X,Y,Z)
        if X == np.nan:
            for addx in range(10):
                X, Y, Z = cam.xyz_at(u+addx, v, median_k=1)
                print("xyz",X,Y,Z)
                if not X == None:
                    break

        print(f"Pixel ({u},{v}) -> X={X:.3f} m, Y={Y:.3f} m, Z={Z:.3f} m")
    
    finally:
        cam.close()
    print("xyz",X,Y,Z)
    x,y=fk_solver.coor(positions[1],positions[2],Z,-Y)

    shw,elb=ik_solver.ik_2link_planar(x+x/9,y+.08)
    print("data",x,y,shw,elb)
    plan = {
    "yaw": {"rad": positions[0]+0.1, "delay": 0},
    "shoulder": {"rad": shw, "delay": 0},
    "elbow": {"rad": elb, "delay": 0},
    "wrist": {"rad": 0.0, "delay": 0},
    "gripper": {"rad": 0, "delay": 0}}
    move_with_plan(card, plan)
    sleep(4)

    #up_up(card,5)
    #zero(card)
    safe_pick(card,1)
    print( arm_feedback.get_positions(card))
    #place_bottle_pos(card,3)
    sleep(2)
    zero_except_gripper(card)
    #gripper(card,rad,2)
    
    arm_feedback.get_positions(card)
    place_bottle_position(card,3)
    gripper_open(card)
    arm_feedback.get_positions(card)
    color(card,0,1,0)
    rest(card,5)
    print('over')

    
except Exception as e:
    logger.error(f"Failed: {str(e)}")
    raise
finally:
    time.sleep(1)
    card.close()
    print("QArm connection closed.")
try:
    version = qh.HIL.get_version()
    logger.info(
        f"Quanser HIL Version: {version.major}.{version.minor}.{version.release} (Build {version.build})"
    )

    # Initialize hardware interface
    card = qh.HIL()
    print(1)
    card.open("qarm_usb", "0")
    print(2)
    logger.info("Hardware card connected successfully.")
    
    is_valid = card.is_valid()
    print(3)
    logger.info(f"Card validity: {is_valid}")

    if not is_valid:
        raise RuntimeError("Invalid hardware card detected.")
    
    #Start
    rest(card)
    rest(card)
    arm_actions.rainbow(card, 6.0, 10.0, 1.0, 0.3)
    
    
except Exception as e:
    logger.error(f"Failed: {str(e)}")
    raise
finally:
    time.sleep(1)
    card.close()
    print("QArm connection closed.")











# https://docs.quanser.com/quarc/documentation/qarm_usb.html
# https://docs.quanser.com/quarc/documentation/python/

# INPUTS
# - Analog Inputs
#       0~4 - User Connector 1 Analog Input Voltages (0 to +5V)
#       5~9 - Current to each servo motor joint (A) -> Yaw, Shoulder, Elbow, Wrist, Gripper
# - Digital Inputs/Outputs
#       0~17 -  User Connector 1 and User Connector 2 digital I/O (0 to +5V)
# - Encorder Inputs
#       0 - Yaw -> 4X quadrature mode (-32,768 to +32,767) (shared with I/O  0,1)
# Other Inputs 
#                   Position(rad)   Velocity (rad/s)    Temperature(C)      PWM Reading
#      Yaw          1000            3000                10000               11000
#      Shoulder     1001            3001                10001               11001  
#      Elbow        1002            3002                10002               11002
#      Wrist        1003            3003                10003               11003 
#      Gripper      1004            3004                10004               11004


# OUTPUTS
# - Analog Outputs - NONE
# - PWM Outputs
#       0~2 - (shared with I/O  7,8,9)
# Other Outputs 
#                   Position(rad)       PWM Reading
#      Yaw          1000(±3)            11000
#      Shoulder     1001(±ℼ/2)          11001  
#      Elbow        1002(-1.74, +1.39)  11002
#      Wrist        1003(±3)            11003 
#      Gripper      1004(%)             11004
#      RGB LED Base [11005,11006,11007]
#      RED on Bicep [11008]

# Configure logging for debugging and monitoring

# # Define channels for analog inputs (joint currents: channels 5-9)
    # analog_channels = np.array([5, 6, 7, 8, 9], dtype=np.uint32)  # Base, Shoulder, Elbow, Wrist, Gripper
    # num_analog_channels = len(analog_channels)
    # analog_buffer = np.zeros(num_analog_channels, dtype=np.float64)

    # # # Read joint currents (analog inputs)
    # print("Reading joint currents...")
    # card.read_analog(analog_channels, num_analog_channels, analog_buffer)
    # for i, channel in enumerate(analog_channels):
    #     print(f"Joint {i} (Channel {channel}) current: {analog_buffer[i]:.3f} A")
# rs_xyz_api.py
# Call xyz_at(u, v) -> (X, Y, Z) in meters for the current RGB pixel












