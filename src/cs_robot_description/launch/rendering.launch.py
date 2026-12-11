import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration


NVIDIA_ENVIRONMENT = {
    '__NV_PRIME_RENDER_OFFLOAD': '1',
    '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
}
NVIDIA_EGL_VENDOR_FILE = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'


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

    # Wayland 桌面下 Qt5 + Ignition Gazebo 6 (ogre2) 3D 视口必黑/空白；强制走 X11/XWayland (xcb)
    common_actions = []
    if environment.get('DISPLAY') and not environment.get('QT_QPA_PLATFORM'):
        common_actions.append(SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'))

    if backend == 'auto' and environment.get('LIBGL_ALWAYS_SOFTWARE', '').lower() in ('1', 'true'):
        return common_actions + [LogInfo(msg='保留显式 LIBGL_ALWAYS_SOFTWARE 设置；当前使用软件渲染。')]

    # 优先尝试 NVIDIA PRIME 硬件渲染（双显卡笔记本也能默认切到独显）
    candidate = dict(environment, **NVIDIA_ENVIRONMENT)
    nv_renderer = probe_renderer(candidate)
    if nv_renderer is not None and 'nvidia' in nv_renderer.lower():
        nv_env = dict(NVIDIA_ENVIRONMENT)
        # 同步锁定 NVIDIA EGL ICD，避免 ogre2 初始化 EGL 时误走 Mesa 报 failed to create dri2 screen
        if os.path.isfile(NVIDIA_EGL_VENDOR_FILE) and not environment.get('__EGL_VENDOR_LIBRARY_FILENAMES'):
            nv_env['__EGL_VENDOR_LIBRARY_FILENAMES'] = NVIDIA_EGL_VENDOR_FILE
        return common_actions + [SetEnvironmentVariable(name, value) for name, value in nv_env.items()] + [
            LogInfo(msg=f'启用 NVIDIA 硬件渲染：{nv_renderer}')]

    if backend == 'nvidia':
        raise RuntimeError('NVIDIA OpenGL 探测失败；请检查驱动、DISPLAY 和 glxinfo，或使用 render_backend:=auto / system')

    # 非 NVIDIA 环境自动回退到系统当前 OpenGL（Intel / AMD 核显、虚拟机或软件渲染），不中断启动
    current = probe_renderer(environment)
    if current is None:
        return common_actions + [LogInfo(msg='未检测到 NVIDIA 且无法探测 OpenGL（缺少 DISPLAY 或 glxinfo），保持系统默认渲染环境。')]
    if any(name in current.lower() for name in ('llvmpipe', 'softpipe', 'software rasterizer', 'swrast')):
        return common_actions + [LogInfo(msg=f'警告：当前为软件渲染（{current}），仿真帧率可能较低；无独显可加 rviz:=false 减轻负载。')]
    return common_actions + [LogInfo(msg=f'启用系统硬件 OpenGL 渲染：{current}')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('render_backend', default_value='auto', choices=['auto', 'nvidia', 'system'],
                              description='默认 auto（优先 NVIDIA 独显，无独显自动回退系统 OpenGL）；nvidia 强制独显；system 原样继承环境'),
        OpaqueFunction(function=configure_rendering),
    ])
