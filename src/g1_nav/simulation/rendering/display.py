"""Viewer-only cutaway: sensor geometry and physical walls stay opaque/solid."""


def apply_mujoco_cutaway(model, scene_name):
    # Call only on the renderer's private model, never on the physics model.
    if scene_name != '305':
        return
    import mujoco
    for gid in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ''
        if name.startswith('corridor_outer_wall_') and '_visual_' in name:
            model.geom_rgba[gid, 3] = .12
