import unreal as u
E = u.EditorLevelLibrary
assert E.load_level("/Game/Combined_Scene/Maps/Combined_Scene/Combined_Scene")
n = 0
for a in E.get_all_level_actors():
    if a.get_actor_label() == "Combined_Scene_Copy_of_Bike_top_level_part_1220_light_Prop":
        for c in a.get_components_by_class(u.StaticMeshComponent):
            c.set_collision_profile_name("NoCollision")
            c.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
            n += 1
assert n == 1, n
assert E.save_current_level()
u.log("BIKEFIX done %d" % n)
