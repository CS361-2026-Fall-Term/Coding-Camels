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



SCREEN = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))
clock = pygame.time.Clock()

# Create a 3D surface
surface = pygame3d.Surface3D((SCREEN_WIDTH, SCREEN_HEIGHT))

# Configure background color
surface.background_color = (145, 216, 255) # Sky blue

# Loading a model
Environment = surface.load_mesh('objs/landscape.obj')
Environment.position = (0, 20, -2)
Environment.rotation = (0, 90, 90)

drone = surface.load_mesh('objs/cube.obj')
drone.position = (0, 20, -2)


# Add a light
light = surface.add_light('point')
light.position = (20, 20, 20)

light2 = surface.add_light('ambient')
light2.color = (50, 50, 50)

# Main game loop



target = [0.0, 0.0, 0.0]  # The point the camera focuses on/pans around
radius = 1.0             # Zoom distance from target
yaw = 0.0                 # Horizontal angle (radians)
pitch = 0.2               # Vertical angle (radians)

# Sensitivity modifiers
rotate_speed = 0.005
pan_speed = 0.02
zoom_speed = 1.5
dragging_orbit = False
dragging_pan = False












def get_font(size): # Returns Press-Start-2P in the desired size
    return pygame.font.Font("pygame/assets/font.ttf", size)

def play(data):
    print(data['SPEED'])
    print(data['ROTATION'])

    drone.rotation = (0, data['ROTATION'], 0)
    fps_font = pygame.font.Font(None, 28)

    while True:
        drone.position += (0, data['SPEED'] * 0.01, 0)


        for event in pygame.event.get():
            global radius, yaw, pitch, target, dragging_orbit, dragging_pan
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE or event.key == pygame.K_i:
                    main_menu()
            elif event.type == pygame.MOUSEBUTTONDOWN:
                # Left Click orbits
                if event.button == 1:
                    dragging_orbit = True
                # Middle Click (or Shift + Left Click) pans the target point
                elif event.button == 2:
                    dragging_pan = True
                
                # --- ZOOM CONTROL (Scroll Wheel) ---
                elif event.button == 4:  # Scroll Up
                    radius = max(2.0, radius - zoom_speed)
                elif event.button == 5:  # Scroll Down
                    radius = min(50.0, radius + zoom_speed)

            elif event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    dragging_orbit = False
                elif event.button == 2:
                    dragging_pan = False

            # --- MOUSE MOVEMENT ---
            elif event.type == pygame.MOUSEMOTION:
                dx, dy = event.rel
                
                # Orbit Mode (Left Click dragging)
                if dragging_orbit and not pygame.key.get_mods() & pygame.KMOD_SHIFT:
                    yaw += dy * rotate_speed
                    pitch += dx * rotate_speed * -1
                    # Clamp pitch slightly before vertical poles to prevent visual flipping
                    pitch = max(-math.pi/2 + 0.05, min(math.pi/2 - 0.05, pitch))
                
                # Pan Mode (Middle Click OR Shift + Left Click dragging)
                if dragging_pan or (dragging_orbit and pygame.key.get_mods() & pygame.KMOD_SHIFT):
                    # Calculate movement local to the camera orientation
                    target[0] -= dx * pan_speed * math.cos(yaw)
                    target[1] += dy * pan_speed  # Screen-space Y movement matches vertical pan
                    target[2] -= dx * pan_speed * math.sin(yaw)

        # --- UPDATE PYGAME3D CAMERA MATRIX ---
        # 1. Calculate Cartesian X, Y, Z coordinates around the focus target point
        cam_x = target[0] + radius * math.cos(pitch) * math.sin(yaw)
        cam_y = target[1] + radius * math.sin(pitch)
        cam_z = target[2] + radius * math.cos(pitch) * math.cos(yaw)

        # 2. Convert raw angles from standard Radians to Degrees for pygame3d properties
        deg_yaw = math.degrees(yaw)
        deg_pitch = -math.degrees(pitch) # Invert if your camera tilts backwards

        # 3. Explicitly update surface camera properties
        surface.camera.position = (cam_x, cam_y, cam_z)
        surface.camera.rotation = (deg_pitch, deg_yaw, 0)














        Environment.rotation += (0.1, 0, 0) # Rotate the Environment
        surface.render() # Render the surface to display the newest updates
        SCREEN.blit(surface, (0, 0))
        fps_text = fps_font.render(f"FPS: {clock.get_fps():.0f}", True, WHITE)
        fps_rect = fps_text.get_rect(topright=(SCREEN.get_width() - 10, 10))
        SCREEN.blit(fps_text, fps_rect)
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

    # An empty label that is used to add a seperation between the two buttons
    MENU.add.label(title="")

    # Exit button that is used to terminate the program
    MENU.add.button(title="Exit", action=pygame_menu.events.EXIT,
                        font_color=WHITE, background_color=RED)


    # Lets us loop the main menu on the screen
    MENU.mainloop(SCREEN)




main_menu()

