import time
import yolo_object_detection as cam
import arm_feedback
import math
import numpy as np
from quanser.hardware import Clock
import quanser.hardware as qh
import time
import logging
from array import array
from arm_actions import *
import console_udp_reader as joy5

pi=math.pi

def sleep(t):
    time.sleep(t)

def inout(y,yy):
    if abs(round(yy,2))==0 :
            yy=0
    print("pos",round(y,2),"add",round(yy,2),"move to",round(y,2) + round(yy,2))
    return round(y+yy,2)


logging.basicConfig(
    level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s"
)
logger = logging.getLogger(__name__)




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
    zero(card,3)
    #scanning_pos(card,3)
    #gripper_close(card,1)
    #gripper_open(card,0)
    #print(cam.get_loc_int())
    k=1
    Yaw=0
    Elbow =0 
    Wrist =0
    Gripper =0
    gg=0
    kk=.03
    y,s,e,w,g=arm_feedback.get_positions(card)[:5]
    while k==1:
        color(card,1)
        start=time.perf_counter()
        state = joy5.get_gamepad_state()
        jll,jlf,jrl,jrf,l2,r2,lk,fk,k3,k2,k4,k1,l1,r1,select,st,*n=state
        Yaw,Shoulder,Elbow,Wrist,gpo,gpc=-jll,-jlf,jrf,jrl,l2,r2
        Yaw*=kk
        print (Yaw)
        Shoulder*=kk
        Elbow*=kk
        Wrist*=kk
        if abs(Yaw)>.02:
            Yaw=Yaw
        else:Yaw=0
        if select==1:
            color(card,1,0,0)
            k=0
            print("end")
            break
        elif l2==1 :
            color(card,1,1)
            gg=0
        elif l1==1 :
            gg=gg-.1
        elif r2==1 :
            color(card,1,1)
            gg=safe_pick(card)
        elif r1==1 :
            gg=gg+.1
        elif k1==1 or k2==1 or k3==1:
            color(card,k1,k2,k3)
        elif fk==1 and lk==+1:
            #colormix(card)
            color(card,1,1,1)
            y,s,e,w,g=zero(card,3)
            
        elif fk==1:
            color(card,0,0,1)
            #zero(card,3)
            y=0
        elif fk==-1:
            color(card,0,0,1)
            #rest(card,3)
            
            e=0
        elif lk==-1:
            color(card,0,0,1)
            #rest(card,3)
            w=0
        elif lk==+1:
            color(card,0,0,1)
            #rest(card,3)
            s=0
        y=inout(y,Yaw)
        s=inout(s,Shoulder)
        e=inout(e,Elbow)
        w=inout(w,Wrist)
        plan = {"yaw": {"rad": y, "delay": 0.},
        "shoulder": {"rad": s, "delay": 0},
        "elbow": {"rad": e, "delay": 0},
        "wrist": {"rad": 0, "delay": 0},
        "gripper": {"rad": gg , "delay": 0}
        }
        arm_feedback.get_velocities(card)
        move_with_plan(card, plan)
        print("-"*80)
        print("loop time",time.perf_counter() - start)
        
        #sleep(.19)
    arm_feedback.get_positions(card)
    #rest(card)
    print('over')
    sleep(4)

    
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