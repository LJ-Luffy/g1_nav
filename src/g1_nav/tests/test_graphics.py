import tempfile
import unittest
from pathlib import Path
from g1_nav.simulation.rendering.graphics import rendering_environment


class GraphicsTests(unittest.TestCase):
    def test_machine_without_loaded_driver_keeps_system_selection(self):
        with tempfile.TemporaryDirectory() as root:
            self.assertEqual(rendering_environment({},Path(root)),{})

    def test_loaded_driver_and_gpu_enable_process_local_offload(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'version').touch();(root/'gpus/card').mkdir(parents=True)
            self.assertEqual(rendering_environment({},root)['__NV_PRIME_RENDER_OFFLOAD'],'1')
            for choice in ({'__NV_PRIME_RENDER_OFFLOAD':'0'},
                           {'LIBGL_ALWAYS_SOFTWARE':'1'},
                           {'__GLX_VENDOR_LIBRARY_NAME':'mesa'}):
                self.assertEqual(rendering_environment(choice,root),{})
