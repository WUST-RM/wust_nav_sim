import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration


NVIDIA_ENVIRONMENT = {
    '__NV_PRIME_RENDER_OFFLOAD': '1',
    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
}


def probe_renderer(environment):
    try:
        result = subprocess.run(['glxinfo', '-B'], env=environment, capture_output=True,
                                text=True, timeout=3, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    for line in result.stdout.splitlines():
        if line.startswith('OpenGL renderer string:'):
            return line.partition(':')[2].strip()
    return None


def configure_rendering(context):
    backend = LaunchConfiguration('render_backend').perform(context)
    if backend == 'system':
        return []
    if backend not in ('auto', 'nvidia'):
        raise ValueError('render_backend must be auto, nvidia or system')
    environment = dict(context.environment)
    if backend == 'auto' and environment.get('LIBGL_ALWAYS_SOFTWARE', '').lower() in ('1', 'true'):
        return [LogInfo(msg='保留显式 LIBGL_ALWAYS_SOFTWARE 设置；当前使用软件渲染。')]

    # 优先尝试 NVIDIA PRIME 硬件渲染（双显卡笔记本也能默认切到独显）
    candidate = dict(environment, **NVIDIA_ENVIRONMENT)
    nv_renderer = probe_renderer(candidate)
    if nv_renderer is not None and 'nvidia' in nv_renderer.lower():
        return [SetEnvironmentVariable(name, value) for name, value in NVIDIA_ENVIRONMENT.items()] + [
            LogInfo(msg=f'启用 NVIDIA 硬件渲染：{nv_renderer}')]

    if backend == 'nvidia':
        raise RuntimeError('NVIDIA OpenGL 探测失败；请检查驱动、DISPLAY 和 glxinfo，或使用 render_backend:=auto / system')

    # 非 NVIDIA 环境自动回退到系统当前 OpenGL（Intel / AMD 核显、虚拟机或软件渲染），不中断启动
    current = probe_renderer(environment)
    if current is None:
        return [LogInfo(msg='未检测到 NVIDIA 且无法探测 OpenGL（缺少 DISPLAY 或 glxinfo），保持系统默认渲染环境。')]
    if any(name in current.lower() for name in ('llvmpipe', 'softpipe', 'software rasterizer', 'swrast')):
        return [LogInfo(msg=f'警告：当前为软件渲染（{current}），仿真帧率可能较低；无独显可加 rviz:=false 减轻负载。')]
    return [LogInfo(msg=f'启用系统硬件 OpenGL 渲染：{current}')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('render_backend', default_value='auto', choices=['auto', 'nvidia', 'system'],
                              description='默认 auto（优先 NVIDIA 独显，无独显自动回退系统 OpenGL）；nvidia 强制独显；system 原样继承环境'),
        OpaqueFunction(function=configure_rendering),
    ])
