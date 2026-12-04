"""Run the real experiment client (simulator_main.py) for a fixed time and
report its render-loop rate (pygame.display.flip calls) and the server frame
rate it sees. Run with cwd = scratch dir so driving_log CSVs land there.
usage: python client_fps_run.py SECONDS"""
import os, runpy, sys, threading, time
import pygame

T = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
APP = r"C:\Users\28984\Desktop\Project\aggressive_driving\carla_0.9.15\WindowsNoEditor\aggressive_driving"
sys.path.insert(0, APP)
flips = []
_orig = pygame.display.flip


def flip(*a, **k):
    flips.append(time.monotonic())
    return _orig(*a, **k)


pygame.display.flip = flip


def stopper():
    time.sleep(T)
    now = time.monotonic()
    win = [t for t in flips if t > now - 20.0]
    fps = (len(win) - 1) / (win[-1] - win[0]) if len(win) > 2 else 0.0
    gaps = sorted(b - a for a, b in zip(win, win[1:]))
    p95 = gaps[int(0.95 * (len(gaps) - 1))] * 1000 if gaps else float("nan")
    with open("client_fps_result.txt", "w") as f:
        f.write("client loop %.1f fps over last 20 s (p95 frame gap %.1f ms, %d frames total)\n" % (fps, p95, len(flips)))
    pygame.event.post(pygame.event.Event(pygame.QUIT))


threading.Thread(target=stopper, daemon=True).start()
sys.argv = [os.path.join(APP, "simulator_main.py"), "--no-sound"]
runpy.run_path(sys.argv[0], run_name="__main__")
