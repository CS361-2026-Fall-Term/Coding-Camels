# Basic model loading and rendering

import math
import pygame
import pygame3d
import sys
import pygame_menu


# Initialize the pygame library
pygame.init()

SCREEN_WIDTH = 1280
SCREEN_HEIGHT = 720
RED = (255, 0, 0)
GREEN = (0, 255, 0)
BLUE = (0, 0, 255)
CYAN = (0, 100, 100)
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
STARTING_POSITION = (0, 30, -2)
DESTINATION_POSITION = (0, 0, 0)


SCREEN = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
clock = pygame.time.Clock()

# Create a 3D surface
surface = pygame3d.Surface3D((SCREEN_WIDTH, SCREEN_HEIGHT))

# Configure background color
surface.background_color = (145, 216, 255) # Sky blue

# Loading a model
Environment = surface.load_mesh('objs/rw.obj')
Environment.position = (0, 30, -20)
Environment.rotation = (0, 90, 90)

drone = surface.load_mesh('objs/sphere.obj')
drone.position = STARTING_POSITION
drone.core.set_color((0.0, 1.0, 1.0, 1.0))
drone.core.set_two_sided(True)

# Add a light
light = surface.add_light('point')
light.position = (20, 20, 20)

light2 = surface.add_light('ambient')
light2.color = (50, 50, 50)

# Main game loop



target = [0.0, 0.0, 0.0]  # The point the camera focuses on/pans around
radius = 5.0             # Zoom distance from target
yaw = 0.0                 # Horizontal angle (radians)
pitch = 0.2               # Vertical angle (radians)

# Sensitivity modifiers
rotate_speed = 0.005
pan_speed = 0.02
zoom_speed = 1.5
dragging_orbit = False
dragging_pan = False












def parse_coordinates(text, default=(0.0, 0.0, 0.0)):
    """
    Parses a string like '10, 5, 20' into a tuple of 3 floats: (10.0, 5.0, 20.0).
    Returns `default` if the input string is invalid.
    """
    print(f"Parsing coordinates from input: '{text}'")
    try:
        # Split by comma and strip extra spaces around numbers
        parts = [p.strip() for p in text.split(',')]
        
        # Ensure we got exactly 3 values (X, Y, Z)

        if len(parts) != 3:
            return default
            
        # Convert each part to float
        x, y, z = [float(p) for p in parts]
        return (x, y, z)
        
    except ValueError:
        # Triggered if someone types non-numbers like '10, abc, 20'
        print(f"Warning: '{text}' is not a valid X,Y,Z coordinate.")
        return default


    
def play(data):
    print(data['SPEED'])
    print(data['ROTATION'])

    #drone.rotation = (0, 0, data['ROTATION'])
    fps_font = pygame.font.Font(None, 28)
    DESTINATION_POSITION = parse_coordinates(data.get('destination_coords', '0, 0, 0'), default=(0.0, 0.0, 0.0))
    print(drone.position)
    print(DESTINATION_POSITION)
    while True:


        for event in pygame.event.get():
            global radius, yaw, pitch, target, dragging_orbit, dragging_pan
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE or event.key == pygame.K_i:
                    main_menu()
            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1:
                    dragging_orbit = True
                elif event.button == 4:  # Scroll Up
                    radius = max(2.0, radius - zoom_speed)
                elif event.button == 5:  # Scroll Down
                    radius = min(50.0, radius + zoom_speed)
            elif event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    dragging_orbit = False

            # --- MOUSE MOVEMENT ---
            elif event.type == pygame.MOUSEMOTION:
                dx, dy = event.rel
                
                # Orbit Mode (Left Click dragging)
                if dragging_orbit and not (pygame.key.get_mods() & pygame.KMOD_SHIFT):
                    yaw += dx * rotate_speed   # Horizontal offset around drone
                    pitch -= dy * rotate_speed # Vertical tilt angle
                    # Clamp pitch to prevent camera flip at extreme vertical angles
                    pitch = max(-math.pi/2 + 0.05, min(math.pi/2 - 0.05, pitch))

        # --- UPDATE CAMERA MATRIX ---
        # Assume `drone.yaw` is the drone's facing direction in radians.
        # Add drone.yaw so yaw = 0 points directly behind the drone (180 deg offset).
        effective_yaw = math.radians(drone.rotation[1]) + yaw + math.pi

        # 1. Scale horizontal radius by cos(pitch) so it pulls inward as pitch tilts up/down
        ground_dist = radius * math.cos(pitch)

        # 2. X and Y stay on your working orbit circle, scaled by ground_dist
        cam_x = drone.position[0] + ground_dist * math.sin(effective_yaw)
        cam_y = drone.position[1] + ground_dist * math.cos(effective_yaw)

        # 3. Z handles vertical height around the sphere
        cam_z = drone.position[2] - radius * math.sin(pitch)

        # 4. Rotations
        deg_yaw = -math.degrees(effective_yaw) + 180
        deg_pitch = math.degrees(pitch)

        surface.camera.position = (cam_x, cam_y, cam_z)
        surface.camera.rotation = (deg_yaw, deg_pitch, 0)


        dx = DESTINATION_POSITION[0] - drone.position[0]
        dy = DESTINATION_POSITION[1] - drone.position[1]
        dz = DESTINATION_POSITION[2] - drone.position[2]
        
        # 2. Calculate remaining distance
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        
        # 3. Stop moving if we're already at destination (or close enough)
        step = data['SPEED'] * clock.tick(60) / 1000.0
        if distance > step and distance != 0:
            # 4. Normalize and move forward

            new_x = drone.position[0] + (dx / distance) * step
            new_y = drone.position[1] + (dy / distance) * step
            new_z = drone.position[2] + (dz / distance) * step
            drone.position = (new_x, new_y, new_z)












        #Environment.rotation += (0.1, 0, 0) # Rotate the Environment
        surface.render() # Render the surface to display the newest updates
        SCREEN.blit(surface, (0, 0))
        fps_text = fps_font.render(f"FPS: {clock.get_fps():.0f}", True, WHITE)
        fps_rect = fps_text.get_rect(topright=(SCREEN.get_width() - 10, 10))

        pos_text = fps_font.render(f"Position: {drone.position[0]:.1f}, {drone.position[1]:.1f}, {drone.position[2]:.1f}", True, WHITE)
        pos_rect = pos_text.get_rect(topright=(SCREEN.get_width() - 10, 40))
        SCREEN.blit(fps_text, fps_rect)
        SCREEN.blit(pos_text, pos_rect)
        pygame.display.update()
        clock.tick(60) # 60 FPS

def main_menu():
    MENU = pygame_menu.Menu(title="Main Menu",
                       width=SCREEN_WIDTH,
                       height=SCREEN_HEIGHT,
                       theme=pygame_menu.themes.THEME_GREEN)


    def confirm_set():
        data = MENU.get_input_data()
        play(data)
    
    # Adjusting the default values
    MENU._theme.widget_alignment = pygame_menu.locals.ALIGN_CENTER


    # Button that takes to the settings menu when clicked
    MENU.add.button(title="Play", action=confirm_set,
                        font_color=WHITE, background_color=GREEN)

    
    MENU.add.range_slider(title="SPEED", default=1, range_values=(
        0, 100), increment=1, value_format=lambda x: str(int(x)), rangeslider_id="SPEED")

    MENU.add.range_slider(title="ROTATION", default=45, range_values=(
        0, 100), increment=1, value_format=lambda x: str(int(x)), rangeslider_id="ROTATION")

    MENU.add.text_input(
        title='Target (X,Y,Z): ',
        default='0, 0, 0',
        textinput_id='destination_coords'
    )
    # An empty label that is used to add a seperation between the two buttons
    MENU.add.label(title="")

    # Exit button that is used to terminate the program
    MENU.add.button(title="Exit", action=pygame_menu.events.EXIT,
                        font_color=WHITE, background_color=RED)


    # Lets us loop the main menu on the screen
    MENU.mainloop(SCREEN)




main_menu()

