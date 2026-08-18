import pygame

# Initialize pygame
pygame.init()

# Initialize joysticks
pygame.joystick.init()

# Check the number of connected joysticks
joystick_count = pygame.joystick.get_count()
if joystick_count == 0:
    print("No steering wheel found")
else:
    # Get the first joystick (steering wheel)
    joystick = pygame.joystick.Joystick(0)
    joystick.init()
    print(f"Steering wheel detected: {joystick.get_name()}")

# Main loop
running = True
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

        # Detect button press
        if event.type == pygame.JOYBUTTONDOWN:
            print(f"Button {event.button} pressed")

        # Detect button release
        if event.type == pygame.JOYBUTTONUP:
            print(f"Button {event.button} released")

        # Detect axis input (e.g. steering wheel rotation or throttle pedal)
        if event.type == pygame.JOYAXISMOTION:
            print(f"Axis {event.axis} value: {event.value}")

# Quit pygame
pygame.quit()
