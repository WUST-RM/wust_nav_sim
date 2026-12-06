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
    if backend == 'auto':
        if environment.get('LIBGL_ALWAYS_SOFTWARE', '').lower() in ('1', 'true'):
            return [LogInfo(msg='保留显式 LIBGL_ALWAYS_SOFTWARE 设置；当前使用软件渲染。')]
        current = probe_renderer(environment)
        if current is None:
            return [LogInfo(msg='无法探测 OpenGL（需要 DISPLAY 和 glxinfo），保持系统渲染环境。')]
        if not any(name in current.lower() for name in ('llvmpipe', 'softpipe', 'software rasterizer', 'swrast')):
            return [LogInfo(msg=f'OpenGL 渲染器：{current}')]
    candidate = dict(environment, **NVIDIA_ENVIRONMENT)
    renderer = probe_renderer(candidate)
    if renderer is None or 'nvidia' not in renderer.lower():
        if backend == 'nvidia':
            raise RuntimeError('NVIDIA OpenGL 探测失败；请检查驱动、DISPLAY 和 glxinfo，或使用 render_backend:=system')
        return [LogInfo(msg=f'警告：OpenGL 为 {current}，NVIDIA 切换不可用，界面可能很慢。')]
    return [SetEnvironmentVariable(name, value) for name, value in NVIDIA_ENVIRONMENT.items()] + [
        LogInfo(msg=f'启用 NVIDIA 硬件渲染：{renderer}')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('render_backend', default_value='nvidia', choices=['auto', 'nvidia', 'system'],
                              description='默认 NVIDIA 硬件渲染；auto 自动检测；system 原样继承环境'),
        OpaqueFunction(function=configure_rendering),
    ])
