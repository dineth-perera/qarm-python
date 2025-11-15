import pygame
import socket
import json
import time

# UDP setup
UDP_IP = "192.168.1.7"  # Receiver PC


UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# Init pygame and joystick
pygame.init()
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    print("No joystick found.")
    exit()

joystick = pygame.joystick.Joystick(0)
joystick.init()

print(f"Sending controller data to {UDP_IP}:{UDP_PORT}")

while True:
    pygame.event.pump()

    # Axes
    axes = [round(joystick.get_axis(i), 3) for i in range(joystick.get_numaxes())]

    # D-pad (hat)
    dpad = joystick.get_hat(0) if joystick.get_numhats() > 0 else (0, 0)

    # Buttons
    buttons = [joystick.get_button(i) for i in range(joystick.get_numbuttons())]

    # Build final state list
    state = axes + list(dpad) + buttons
    print(state)
    # Send via UDP
    sock.sendto(json.dumps(state).encode(), (UDP_IP, UDP_PORT))

    time.sleep(0.1)  # ~50 Hz