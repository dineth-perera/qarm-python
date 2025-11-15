import arm_feedback
import quanser.hardware as qh
import time
import logging
from arm_actions import *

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


def sleep(t):
    time.sleep(t)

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
    rest(card,3)
    zero(card,3)
    arm_feedback.get_positions(card)
    rest(card)
    print('over')
    sleep(2)
    #End
    
except Exception as e:
    logger.error(f"Failed: {str(e)}")
    raise
finally:
    time.sleep(1)
    card.close()
    print("QArm connection closed.")










