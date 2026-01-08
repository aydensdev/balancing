import pygame, socket, time

pygame.init()
pygame.joystick.init()
joystick = pygame.joystick.Joystick(0)
joystick.init()

sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect(('10.0.0.24', 12345))  # Pico IP

print("Connected to server")

try:
    last = 0
    while True:
        pygame.event.pump()
        axes = [joystick.get_axis(0), joystick.get_axis(1)]
        if abs(axes[1]-last) > 0.1:
            data = f"{axes}\n".encode()
            sock.sendall(data)
            print(f"Sent: {data}")
            last = axes[1]
        time.sleep(0.01)
finally:
    sock.close()
    print("Closed cleanly")