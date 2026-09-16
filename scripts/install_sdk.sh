#!/usr/bin/env bash
# 一次性安装 Python 绑定和可编辑 SDK；环境变量只作用于本脚本及子进程。
set -e
G1_SDK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
G1_SDK_PREFIX="$(/usr/bin/python3 -c 'import pathlib,sys,yaml; print(pathlib.Path(yaml.safe_load(open(sys.argv[1]))["cyclonedds_prefix"]).expanduser().resolve())' "$G1_SDK_ROOT/config/hardware.yaml")"
if [ ! -f "$G1_SDK_PREFIX/lib/libddsc.so" ]; then
  echo "找不到原生 DDS 库：$G1_SDK_PREFIX/lib/libddsc.so"
  echo '请核对 config/hardware.yaml 中的 cyclonedds_prefix；不必重新克隆 SDK。'
  exit 1
fi
export CYCLONEDDS_HOME="$G1_SDK_PREFIX"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
/usr/bin/python3 -m pip install --user --no-binary=cyclonedds 'cyclonedds==0.10.2'
# numpy、cv2 使用 apt 安装的版本，避免在 ROS Python 环境额外升级这些库。
/usr/bin/python3 -m pip install --user --no-deps --no-build-isolation -e "$G1_SDK_ROOT/unitree_sdk2_python"
/usr/bin/python3 -c 'from unitree_sdk2py.core.channel import ChannelFactoryInitialize; from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient; print("SDK 导入成功；没有初始化 DDS 通道，也没有连接或控制 G1。")'
