"""Project resources and generated workspace locations, shared by all entry points."""
import hashlib
import os
from pathlib import Path


def project_root():
    configured = os.environ.get('G1_NAV_ROOT')
    candidates = [Path(configured).expanduser()] if configured else Path(__file__).resolve().parents
    for directory in candidates:
        if (directory/'config/hardware.yaml').is_file() and (directory/'scripts/start.sh').is_file():
            return directory.resolve()
    raise RuntimeError('找不到项目配置目录，请通过 scripts/start.sh 启动，或设置 G1_NAV_ROOT')


ROOT = project_root()
SOURCE = ROOT/'src'
APP = SOURCE/'g1_nav'
BRINGUP = APP/'bringup'
SIMULATION = APP/'simulation'
SCENES = SIMULATION/'scenes'
ASSET_MANIFESTS = SIMULATION/'assets'
REPORT_TEMPLATES = APP/'evaluation/templates'
CONFIG = ROOT/'config'
MAPS = ROOT/'maps'
LOGS = ROOT/'logs'
VENDOR_ROS = ROOT/'third_party/ros'
SDK = ROOT/'third_party/unitree_sdk2_python'
WORKSPACE = Path.home()/'.cache/g1_nav/workspaces'/hashlib.sha256(str(ROOT).encode()).hexdigest()[:12]
BUILD = WORKSPACE/'build'
INSTALL = WORKSPACE/'install'


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='只读查询项目及构建路径')
    parser.add_argument('name', choices=['root', 'workspace', 'build', 'install'])
    args = parser.parse_args()
    print({'root': ROOT, 'workspace': WORKSPACE, 'build': BUILD, 'install': INSTALL}[args.name])
