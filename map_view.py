# save_minimap_route_with_scale.py
import pygame
import carla
from minimap import Minimap

# Connect CARLA
client = carla.Client("localhost", 2000)
client.set_timeout(10.0)
world_wrapper = type("WorldWrapper", (), {})()
world_wrapper.world = client.get_world()
world_wrapper.player = world_wrapper.world.get_actors().filter("vehicle.*")[0]

# Hide window
pygame.display.init()
pygame.display.set_mode((1, 1), flags=pygame.HIDDEN)
pygame.font.init()

# Generate minimap
mm = Minimap(world_wrapper, width=800, height=400)
mm.set_destination(carla.Location(x=-50, y=245, z=0.0))

# Get surface
surface = mm.get_surface(world_wrapper.player)

# Add a 0.1 mile scale bar at the bottom-left corner
mile_len = 0.1
pix_len = int(mile_len * 1609.344 * mm.scale)
margin = 20
y = surface.get_height() - margin
x0, x1 = margin, margin + pix_len

pygame.draw.line(surface, (255, 255, 255), (x0, y), (x1, y), 4)
pygame.draw.line(surface, (255, 255, 255), (x0, y - 5), (x0, y + 5), 3)
pygame.draw.line(surface, (255, 255, 255), (x1, y - 5), (x1, y + 5), 3)

font = pygame.font.SysFont(None, 24)
surface.blit(font.render("0.1 mile", True, (255, 255, 255)), (x0, y - 28))

# Save image
pygame.image.save(surface, "icon/minimap_route_scale.png")
pygame.quit()
print("Saved icon/minimap_route_scale.png")
