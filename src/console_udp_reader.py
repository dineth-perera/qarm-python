import socket
import json
import time

UDP_IP = "0.0.0.0"   # listen on all interfaces
UDP_PORT = 5005

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

def get_gamepad_state():
    """
    Receive controller state via UDP.
    Returns the same list format as joy4.get_gamepad_state()
    """
    data, addr = sock.recvfrom(4096)
    try:
        state = json.loads(data.decode())
        # print(state)
        return state
    except Exception as e:
        print("Error decoding:", e)
        return[]
    
    
if __name__ == "__main__":
    while True:
        state = get_gamepad_state()
        print(state)   # e.g. [0.0, -0.5, 0.1, 0.0, 0, 1, 0, 1, 0, ...]
        time.sleep(.1)