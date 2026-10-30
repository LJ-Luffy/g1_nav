"""Viewer-only cutaway: sensor geometry and physical walls stay opaque/solid."""
import argparse
import subprocess
import time


def apply_mujoco_cutaway(model, scene_name):
    # Call only on the renderer's private model, never on the physics model.
    if scene_name != '305':
        return
    import mujoco
    for gid in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ''
        if name.startswith('corridor_outer_wall_') and '_visual_' in name:
            model.geom_rgba[gid, 3] = .12


def gazebo_cutaway():
    # Fortress's own GUI service changes only the client's rendering scene.
    # Editing SDF transparency would also affect the GPU lidar's render scene.
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        result = subprocess.run(['ign', 'service', '-l'], capture_output=True,
                                text=True, timeout=5)
        if '/gui/view/transparent' in result.stdout.splitlines():
            # Allow GUI entity/component synchronization after plugin loading.
            time.sleep(3)
            result = subprocess.run(['ign', 'service', '-s', '/gui/view/transparent',
                '--reqtype', 'ignition.msgs.StringMsg', '--reptype', 'ignition.msgs.Boolean',
                '--timeout', '3000', '--req', 'data: "corridor_outer_wall"'],
                capture_output=True, text=True, timeout=5)
            if result.returncode == 0 and 'data: true' in result.stdout:
                print('305走廊外墙：仅三维窗口透明，雷达和物理墙保留', flush=True)
                return
            break  # The service toggles state: do not accidentally toggle twice.
        time.sleep(.5)
    print('未能设置Gazebo走廊观察视图；可右击外墙选择透明显示', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gazebo-cutaway', action='store_true', required=True)
    parser.parse_args()
    gazebo_cutaway()
