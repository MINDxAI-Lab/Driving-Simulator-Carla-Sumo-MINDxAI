# save_minimap_route_with_scale.py
import pygame
import carla
from minimap import Minimap   # 您的 Minimap 类所在文件

# 连接 CARLA
client = carla.Client("localhost", 2000)
client.set_timeout(10.0)
world_wrapper = type("WorldWrapper", (), {})()
world_wrapper.world = client.get_world()
world_wrapper.player = world_wrapper.world.get_actors().filter("vehicle.*")[0]

# 隐藏窗口
pygame.display.init()
pygame.display.set_mode((1, 1), flags=pygame.HIDDEN)
pygame.font.init()

# 生成缩短高度的 minimap（800×400）
mm = Minimap(world_wrapper, width=800, height=400)
mm.set_destination(carla.Location(x=-50, y=245, z=0.0))  # 修改为目标坐标

# 获取表面
surface = mm.get_surface(world_wrapper.player)

# 5) ─── 左下角添加 0.1 mile 标尺 ───
mile_len = 0.1                       # 里程长度（mile）
pix_len = int(mile_len * 1609.344 * mm.scale)   # 换算为像素
margin = 20
y = surface.get_height() - margin
x0, x1 = margin, margin + pix_len

pygame.draw.line(surface, (255, 255, 255), (x0, y), (x1, y), 4)
pygame.draw.line(surface, (255, 255, 255), (x0, y-5), (x0, y+5), 3)
pygame.draw.line(surface, (255, 255, 255), (x1, y-5), (x1, y+5), 3)

font = pygame.font.SysFont(None, 24)
surface.blit(font.render("0.1 mile", True, (255, 255, 255)), (x0, y - 28))

# 保存图片
pygame.image.save(surface, "minimap_route_scale.png")
pygame.quit()
print("✓ minimap_route_scale.png 已生成")
