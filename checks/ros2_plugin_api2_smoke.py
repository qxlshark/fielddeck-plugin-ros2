"""Standalone Plugin API 2 verification for fielddeck-plugin-ros2.

Verifies plugin.json validity, externalRequirements detection without importing
rclpy, setup(api) registration with minimal args, and packed_samples equivalence
when numpy + ROS 2 message packages are available.
"""
from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import types
from types import SimpleNamespace

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
if str(PLUGIN_ROOT) not in sys.path:
    sys.path.insert(0, str(PLUGIN_ROOT))


def test_manifest_and_layout():
    manifest_path = PLUGIN_ROOT / 'plugin.json'
    assert manifest_path.is_file(), 'Missing plugin.json'
    data = json.loads(manifest_path.read_text(encoding='utf-8'))
    assert data['id'] == 'ros2'
    assert data['version'] == '0.3.0'
    assert data['apiVersion'] == 2
    assert data['scope'] == 'both'
    assert isinstance(data['title'], str) and data['title'].strip()
    assert isinstance(data['description'], str) and data['description'].strip()
    assert data['requires'] == []
    assert data['serverEntry'] == 'server/__init__.py'
    assert data['clientDir'] == 'web'
    assert data['clientEntry'] == 'index.js'

    assert (PLUGIN_ROOT / data['serverEntry']).is_file()
    assert (PLUGIN_ROOT / data['clientDir']).is_dir()
    assert (PLUGIN_ROOT / data['clientDir'] / data['clientEntry']).is_file()
    for rel in (
        'server/cloud_io.py',
        'server/media.py',
        'server/media_convert.py',
        'server/node.py',
        'server/ros_data.py',
        'sim/sim.py',
        'sim/mapper.py',
        'sim/gpu_camera.py',
        'native/egl_camera.cpp',
        'native/warehouse.vert',
        'native/warehouse.frag',
        'scripts/build-camera.sh',
        'scripts/run-sim.sh',
        'scripts/fielddeck-ros2-sim.service',
    ):
        assert (PLUGIN_ROOT / rel).is_file(), f'Missing expected file: {rel}'

    ext_reqs = data['externalRequirements']
    assert isinstance(ext_reqs, list) and len(ext_reqs) >= 1
    assert ext_reqs[0]['name'] == 'ROS 2 (rclpy)'
    assert ext_reqs[0]['check'] == 'module:rclpy'
    assert ext_reqs[0]['hint']

    assert 'rclpy' not in sys.modules, 'rclpy must not be imported before requirement check'
    _ = importlib.util.find_spec('rclpy')
    assert 'rclpy' not in sys.modules, 'find_spec must not import rclpy'

    fielddeck_dir = os.environ.get('FIELDDECK_DIR')
    if fielddeck_dir:
        fd_server = str(Path(fielddeck_dir).resolve() / 'server')
        if fd_server not in sys.path:
            sys.path.insert(0, fd_server)
    try:
        from manifest import check_external_requirements, load_manifest
    except ImportError:
        print('PASS: plugin.json schema, layout, and find_spec(rclpy) without importing rclpy')
    else:
        loaded = load_manifest(manifest_path)
        assert loaded.id == 'ros2' and loaded.api_version == 2 and loaded.scope == 'both'
        assert loaded.client_dir == (PLUGIN_ROOT / 'web').resolve()
        assert loaded.client_entry == 'index.js'
        missing = check_external_requirements(loaded)
        assert 'rclpy' not in sys.modules, 'check_external_requirements must not import rclpy'
        if missing:
            assert missing[0]['check'] == 'module:rclpy'
        print('PASS: plugin.json validated by Fielddeck manifest loader and externalRequirements checked without importing rclpy')


def test_setup_without_rclpy():
    assert 'rclpy' not in sys.modules
    injected_kernel = False
    if 'kernel' not in sys.modules:
        try:
            import kernel  # noqa: F401
        except ImportError:
            stub = types.ModuleType('kernel')

            class RequestError(Exception):
                def __init__(self, code, message):
                    super().__init__(message)
                    self.code = code

            stub.RequestError = RequestError
            sys.modules['kernel'] = stub
            injected_kernel = True

    try:
        import server as ros2_plugin

        caps = {}
        ops = {}
        streams = {}
        hooks = {}
        meta = {}

        class FakeApi:
            def __init__(self):
                # Deliberately omit mode and extra to verify remote_server/minimal args compatibility.
                self.args = SimpleNamespace(root=PLUGIN_ROOT)

            def capability(self, perm, roles=()):
                caps[perm] = tuple(roles)

            def operation(self, name, perm, handler, *, background=False):
                ops[name] = (perm, handler, background)

            def stream(self, path, perm, handler):
                streams[path] = (perm, handler)

            def metadata(self, **kwargs):
                meta.update(kwargs)

            def on(self, event, fn):
                hooks[event] = fn

            def packet(self, metadata, payload, *, topic=None):
                return b''

        ros2_plugin.setup(FakeApi())
        assert 'rclpy' not in sys.modules, 'setup(api) must not import rclpy'
        assert caps == {'ros2.read': ('viewer', 'operator'), 'ros2.drive': ('operator',)}
        assert set(ops) == {'subscribe', 'cmd', 'stop', 'goal'}
        assert '/video' in streams and streams['/video'][0] == 'ros2.read'
        assert set(hooks) == {'startup', 'shutdown', 'connect', 'disconnect'}
        assert set(meta) == {'hello', 'health'}
        service = ops['cmd'][1].__self__
        assert service.mode in ('simulation', 'robot')
    finally:
        if injected_kernel:
            sys.modules.pop('kernel', None)

    print('PASS: server/__init__.py setup(api) registers capabilities/ops/stream without importing rclpy')


def test_packed_samples_if_available():
    required = ('numpy', 'nav_msgs', 'sensor_msgs')
    missing = [m for m in required if importlib.util.find_spec(m) is None]
    if missing:
        print(f'SKIP: packed_samples.py requires {", ".join(missing)}')
        return
    proc = subprocess.run(
        [sys.executable, '-B', str(PLUGIN_ROOT / 'checks' / 'packed_samples.py')],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        raise AssertionError(f'packed_samples.py failed:\n{proc.stdout}\n{proc.stderr}')
    print(proc.stdout.strip())


if __name__ == '__main__':
    test_manifest_and_layout()
    test_setup_without_rclpy()
    test_packed_samples_if_available()
