"""Per-process graphics selection; never alter the desktop or GPU driver."""
import os
from pathlib import Path


def rendering_environment(environment=None, driver_root=Path('/proc/driver/nvidia')):
    environment=os.environ if environment is None else environment
    # Respect explicit choices, including software rendering and opt-out=0.
    if any(key in environment for key in
           ('__NV_PRIME_RENDER_OFFLOAD','__GLX_VENDOR_LIBRARY_NAME','LIBGL_ALWAYS_SOFTWARE')):
        return {}
    root=Path(driver_root)
    if (root/'version').is_file() and (root/'gpus').is_dir() and any((root/'gpus').iterdir()):
        # NVIDIA's documented PRIME offload settings for EGL and GLX.
        return {'__NV_PRIME_RENDER_OFFLOAD':'1','__GLX_VENDOR_LIBRARY_NAME':'nvidia'}
    return {}


def gazebo_gui_environment():
    # Qt's basic render loop uses QWindow's update timer: target ~30 fps.
    # Apply only to the GUI process, never to the server or its GPU lidar.
    return {**rendering_environment(), 'QSG_RENDER_LOOP': 'basic',
            'QT_QPA_UPDATE_IDLE_TIME': '33'}
