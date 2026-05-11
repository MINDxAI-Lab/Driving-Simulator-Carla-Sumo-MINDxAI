import tkinter as tk
import random
import carla

class ControlPanel(tk.Tk):
    """A simple Tkinter GUI for common CARLA sandbox controls"""

    def __init__(self, client: carla.Client):
        super().__init__()
        self.client = client
        self.world = client.get_world()
        self.bp_lib = self.world.get_blueprint_library()
        self.spawned_actors = []  # Keep track of NPC ids that we spawn

        self._build_layout()

    # ------------------------------------------------------------------
    # Layout helpers
    # ------------------------------------------------------------------
    def _build_layout(self):
        self.title("CARLA Control Panel")
        self.minsize(400, 240)
        self.configure(padx=12, pady=12)

        # 1. Weather -----------------------------------------------------
        weather_frame = tk.LabelFrame(self, text="Weather Control", font=("Helvetica", 12, "bold"))
        weather_frame.pack(fill="x", pady=6)

        tk.Button(weather_frame, text="Rainy", command=self._set_rainy).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        # tk.Button(weather_frame, text="Snowy", command=self._set_snowy).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        tk.Button(weather_frame, text="Foggy", command=self._set_foggy).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        tk.Button(weather_frame, text="Sunny", command=self._set_sunny).pack(side="left", expand=True, fill="x", padx=6, pady=3)

        # 2. Traffic density --------------------------------------------
        traffic_frame = tk.LabelFrame(self, text="Traffic Density Control", font=("Helvetica", 12, "bold"))
        traffic_frame.pack(fill="x", pady=6)

        tk.Button(traffic_frame, text="Clear NPC", command=self._clear_npc).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        tk.Button(traffic_frame, text="Spawn 10 NPC", command=lambda: self._spawn_npc(10)).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        tk.Button(traffic_frame, text="Spawn 50 NPC", command=lambda: self._spawn_npc(50)).pack(side="left", expand=True, fill="x", padx=6, pady=3)

        # 3. Road barriers ----------------------------------------------
        barrier_frame = tk.LabelFrame(self, text="Road Barrier Generation", font=("Helvetica", 12, "bold"))
        barrier_frame.pack(fill="x", pady=6)

        tk.Button(barrier_frame, text="Clear Barriers", command=self._clear_barriers).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        tk.Button(barrier_frame, text="Add 10 Barriers", command=lambda: self._add_barriers(10)).pack(side="left", expand=True, fill="x", padx=6, pady=3)
        tk.Button(barrier_frame, text="Add 50 Barriers", command=lambda: self._add_barriers(50)).pack(side="left", expand=True, fill="x", padx=6, pady=3)

    # ------------------------------------------------------------------
    # Weather callbacks
    # ------------------------------------------------------------------
    def _set_rainy(self):
        rainy = carla.WeatherParameters(
            cloudiness=100.0,          # Overcast sky
            precipitation=100.0,       # Maximum rain intensity
            precipitation_deposits=100.0,  # Surface puddles
            wetness=100.0,             # Wet effect on asphalt
            wind_intensity=50.0,       # Some lateral wind
            sun_azimuth_angle=0.0,
            sun_altitude_angle=-45.0,
            fog_density=5.0,
            fog_distance=0.0,
        )
        self.world.set_weather(rainy)

    def _set_foggy(self):
        """Heavy-fog scenario for CARLA 0.9.15"""
        foggy = carla.WeatherParameters(
            cloudiness=100.0,  # Dense overcast
            precipitation=0.0,  # No rain
            precipitation_deposits=0.0,
            wetness=10.0,  # Damp pavement without visible puddles
            wind_intensity=15.0,  # Light breeze
            sun_azimuth_angle=0.0,
            sun_altitude_angle=-10.0,  # Low sun for a dim scene
            fog_density=100.0,  # Maximum fog density
            fog_distance=5.0,  # Very short visibility range
            fog_falloff=0.1  # Smooth distance fall-off
        )
        self.world.set_weather(foggy)

    # def _set_snowy(self):
    #     snowy = carla.WeatherParameters(
    #         cloudiness=100.0,
    #         precipitation=100.0,
    #         precipitation_type=1,  #1=Snow
    #         precipitation_deposits=100.0,
    #         wetness=20.0,
    #         wind_intensity=20.0,
    #         sun_azimuth_angle=0.0,
    #         sun_altitude_angle=-45.0,
    #         fog_density=5.0,
    #         fog_distance=0.0,
    #     )
    #     self.world.set_weather(snowy)

    def _set_sunny(self):
        self.world.set_weather(carla.WeatherParameters.ClearNoon)

    # ------------------------------------------------------------------
    # NPC helpers
    # ------------------------------------------------------------------
    def _clear_npc(self):
        for actor in self.world.get_actors().filter("vehicle.*"):
            if actor.attributes.get("role_name") == "autopilot":
                actor.destroy()

    def _spawn_npc(self, num: int):
        spawn_points = self.world.get_map().get_spawn_points()
        random.shuffle(spawn_points)
        bp_candidates = [bp for bp in self.bp_lib.filter("vehicle.*") if int(bp.get_attribute("number_of_wheels").as_int()) == 4]

        batch = []
        for i in range(min(num, len(spawn_points))):
            bp = random.choice(bp_candidates)
            bp.set_attribute("role_name", "autopilot")
            transform = spawn_points[i]
            batch.append(carla.command.SpawnActor(bp, transform).then(
                carla.command.SetAutopilot(carla.command.FutureActor, True)))

        responses = self.client.apply_batch_sync(batch, True)
        self.spawned_actors.extend([r.actor_id for r in responses if not r.error])

    # ------------------------------------------------------------------
    # Barrier helpers
    # ------------------------------------------------------------------
    def _clear_barriers(self):
        actors = [a for a in self.world.get_actors() if a.type_id.startswith("static.prop.")]
        for a in actors:
            a.destroy()

    def _add_barriers(self, num: int):
        """Spawn a fixed large barrier (defined by BARRIER_BP_ID) multiple times."""
        BARRIER_BP_ID = "static.prop.streetbarrier"
        barrier_bp = self.bp_lib.find(BARRIER_BP_ID)
        if barrier_bp is None:
            tk.messagebox.showerror("Error", f"Blueprint '{BARRIER_BP_ID}' not found in library.")
            return

        spawn_pts = random.sample(self.world.get_map().get_spawn_points(), k=num)
        for tr in spawn_pts:
            self.world.try_spawn_actor(barrier_bp, tr)


if __name__ == "__main__":
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)

    app = ControlPanel(client)
    app.mainloop()
