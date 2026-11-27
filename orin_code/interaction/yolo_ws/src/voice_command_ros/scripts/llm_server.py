#!/usr/bin/env python3
import os
from pathlib import Path
import rospy
import rospkg

if __name__ == '__main__':
    rospy.init_node('voice_llm')
    root = Path(rospkg.RosPack().get_path('voice_command_ros')).parents[1] / '.voice_runtime'
    binary = root / 'llama.cpp/build/bin/llama-server'
    model = rospy.get_param('~model', str(root / 'models/Qwen3-4B-Instruct-2507-Q4_K_M.gguf'))
    if not binary.is_file() or not Path(model).is_file():
        raise RuntimeError('Local llama-server or model missing')
    # 本机对照测试中关闭 graph 捕获/重放后更稳定，仍使用 CUDA GPU。
    os.environ['GGML_CUDA_DISABLE_GRAPHS'] = '1'
    args = [str(binary), '-m', model, '--host', '127.0.0.1', '--port',
            str(rospy.get_param('~port', 18080)), '-c', '2048', '-np', '1',
            '-ngl', str(rospy.get_param('~gpu_layers', 99)), '-t', '4',
            '--alias', 'local-command']
    os.execv(str(binary), args)
