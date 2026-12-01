#!/usr/bin/env python3
"""Build an instrumented ROS component for the Isaac workstation's detector/Pixi underlay."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import argparse
import json
import os
from pathlib import Path
import platform
import shlex
import shutil

from install import ROOT, download, export_sources, files, output, run, sha, stage_wrapper

DEPLOY = ROOT / 'deployment'


def checkout(work, name, repository, revision):
    dest = work / name
    run(['git', 'init', '-q', dest])
    run(['git', '-C', dest, 'fetch', '--depth=1', repository, revision])
    run(['git', '-C', dest, 'checkout', '--detach', revision])
    return dest


def underlay(paths, detector, ros, boost, cuda, math, vpi):
    # Source setup.bash in the same detector Pixi environment as the ROS processes.
    pixi = detector/'.pixi/envs/default'
    q = lambda path: shlex.quote(str(path))
    lines = [
        f'if [[ "${{CONDA_PREFIX:-}}" != {q(pixi)} ]]; then',
        f'  eval "$({q(detector/"pixi")} shell-hook --as-is --shell bash --manifest-path {q(detector/"pixi.toml")})"',
        'fi',
        f'source {q(detector/"install/local_setup.bash")}',
    ]
    variables = {
        'LD_LIBRARY_PATH': [ros/'lib', boost/'lib', paths/'opt/nvidia/cvcuda0/lib',
                            vpi/'lib/x86_64-linux-gnu', math/'lib', cuda/'lib',
                            detector/'nvidia/usr/lib/x86_64-linux-gnu', pixi/'lib'],
        'AMENT_PREFIX_PATH': [ros],
        'CMAKE_PREFIX_PATH': [ros, pixi],
        'PYTHONPATH': [ros/'lib/python3.12/site-packages', ros/'local/lib/python3.12/dist-packages'],
    }
    for name, entries in variables.items():
        value = q(':'.join(map(str, entries)))
        lines.append(f'export {name}={value}"${{{name}:+:${name}}}"')
    return '\n'.join(lines) + '\n'


def install(args):
    lock_file = DEPLOY/'workstation.lock.json'
    lock = json.loads(lock_file.read_text())
    pins = json.loads((DEPLOY/'dependencies.lock.json').read_text())
    if platform.machine() != lock['architecture'] or platform.freedesktop_os_release()['VERSION_ID'] != lock['ubuntu']:
        raise ValueError('The workstation recipe requires Ubuntu 24.04 x86_64')
    detector = args.detector.resolve()
    pixi = detector/'.pixi/envs/default'
    prefix, work, cache = args.prefix.resolve(), args.work.resolve(), args.cache.resolve()
    if prefix.exists() or work.exists():
        raise ValueError('Choose new work and prefix directories')
    isaac = args.isaac.resolve()
    isaac_version = (isaac/'VERSION').read_text().strip()
    if isaac_version.split('+')[0].split('-')[0] != lock['isaac_sim']:
        raise ValueError(f"Expected Isaac Sim {lock['isaac_sim']}, found {isaac_version}")
    boost = isaac/'exts/isaacsim.robot_motion.pink/pip_prebundle/cmeel.prefix'
    cuda = detector/'nvidia/usr/local/cuda-13.2/targets/x86_64-linux'
    for path in (detector/'pixi.lock', detector/'install/local_setup.bash', cuda/'lib/libcudart.so',
                 boost/'lib/libboost_thread.so', pixi/'bin/colcon'):
        if not path.is_file():
            raise ValueError(f'Missing workstation prerequisite {path}')
    prefix.mkdir(parents=True)
    work.mkdir(parents=True)
    cache.mkdir(parents=True, exist_ok=True)
    deps = prefix/'dependencies'
    deps.mkdir()
    for entry in lock['archives']:
        # Reuse an existing verified NVIDIA archive even if cached by package name.
        archive = cache/(entry['name']+'.deb')
        if not archive.exists():
            archive = download(entry, cache)
        if sha(archive) != entry['sha256']:
            raise ValueError(f'Archive hash mismatch for {archive}')
        run(['dpkg-deb', '-x', archive, deps])

    ros = deps/'opt/ros/jazzy'
    math = deps/'usr/local/cuda-13.2/targets/x86_64-linux'
    vpi = deps/'opt/nvidia/vpi4'
    upstream = args.wrapper_source
    if upstream is None:
        upstream = checkout(work, 'upstream', 'https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam.git', pins['wrapper_commit'])
        run(['git', '-C', upstream, 'submodule', 'update', '--init', '--depth=1', 'cuvslam'])
    provenance = stage_wrapper(upstream.resolve(), work, pins)
    vision = args.vision_source or checkout(work, 'vision-source', 'https://github.com/ros-perception/vision_opencv.git',
                                            lock['vision_opencv_commit'])
    export_sources(vision, lock['vision_opencv_commit'], ['LICENSE-BSD', 'LICENSE-Apache', 'cv_bridge/include'], work/'vision')
    install_dir = prefix/'install'
    base_setup = prefix/'underlay.bash'
    base_setup.write_text(underlay(deps, detector, ros, boost, cuda, math, vpi))
    setup = prefix/'setup.bash'
    setup.write_text(f'source {shlex.quote(str(base_setup))}\nsource {shlex.quote(str(install_dir/"local_setup.bash"))}\n')

    def command(arguments, script=base_setup):
        return ['/bin/bash', '-ec', 'source "$1"\nshift\nexec "$@"', 'workstation', script, *arguments]

    env = dict(os.environ, CMAKE_BUILD_PARALLEL_LEVEL=str(args.jobs))
    packages = ['visual_odometry_interfaces', 'visual_odometry']
    source = work/'project'
    source.mkdir()
    for package in packages:
        shutil.copytree(ROOT/package, source/package, ignore=shutil.ignore_patterns('__pycache__'))
    archiver = pixi/'bin/x86_64-conda-linux-gnu-ar'
    ranlib = pixi/'bin/x86_64-conda-linux-gnu-ranlib'
    run(command(['colcon', '--log-base', work/'log', 'build', '--base-paths', source,
                 '--build-base', work/'build', '--install-base', install_dir, '--merge-install',
                 '--executor', 'sequential', '--cmake-args', '-DCMAKE_BUILD_TYPE=Release', '-DBUILD_TESTING=ON',
                 f'-DCMAKE_AR:FILEPATH={archiver}', f'-DCMAKE_RANLIB:FILEPATH={ranlib}']),
        cwd=work, env=env)
    cmake = ['cmake', '-S', DEPLOY/'workstation-wrapper', '-B', work/'wrapper-build',
             f'-DCMAKE_CXX_COMPILER={pixi/"bin/g++"}', '-DCMAKE_BUILD_TYPE=RelWithDebInfo',
             '-DCMAKE_CXX_FLAGS_RELWITHDEBINFO=-O2 -DNDEBUG',
             f'-DCMAKE_INSTALL_PREFIX={install_dir}', f'-DWRAPPER_SOURCE={work/"nvidia_wrapper"}',
             f'-DNVIDIA_ROS={ros}', f'-DCUDA_PREFIX={cuda}', f'-DMATH_PREFIX={math}',
             f'-DVPI_PREFIX={vpi}', f'-DBOOST_PREFIX={boost}', f'-DPIXI_PREFIX={pixi}',
             f'-DCV_BRIDGE_HEADERS={work/"vision/cv_bridge/include"}']
    run(command(cmake, setup), cwd=work)
    run(command(['cmake', '--build', work/'wrapper-build', '--target', 'install', '--parallel', args.jobs], setup), cwd=work)
    run(command(['ctest', '--test-dir', work/'build/visual_odometry', '--output-on-failure'], setup), cwd=work)
    library = install_dir/'lib/libvisual_slam_node.so'
    linked = output(command(['ldd', library], setup), cwd=work)
    if 'not found' in linked:
        raise ValueError('Unresolved ELF dependencies:\n'+linked)
    # Resolve through the same ament resource API used by the component manager.
    code = ("from ament_index_python.resources import get_resource; from pathlib import Path; "
            "r,p=get_resource('rclcpp_components','isaac_ros_visual_slam'); "
            "print((Path(p)/r.strip().split(';')[1]).resolve())")
    if Path(output(command(['python', '-c', code], setup))) != library:
        raise ValueError('Component resource selects a different wrapper')
    (prefix/'link-check.txt').write_text(linked+'\n')
    manifest = dict(schema_version=1, architecture=lock['architecture'], cuda=lock['cuda'],
                    isaac_sim=isaac_version, gravity_source='native', upstream=provenance,
                    sources=files(source), build_recipe_sha256=sha(Path(__file__)),
                    wrapper_cmake_sha256=sha(DEPLOY/'workstation-wrapper/CMakeLists.txt'),
                    lock_sha256=sha(lock_file), archives=lock['archives'],
                    vision_opencv_commit=lock['vision_opencv_commit'],
                    pixi_lock_sha256=sha(detector/'pixi.lock'), pixi_prefix=str(pixi),
                    camera_messages=files(detector/'install/share/rgbd_camera_interfaces/msg'),
                    compiler=output([pixi/'bin/g++', '--version']).splitlines()[0],
                    library_sha256=sha(library), sdk_sha256=sha(ros/'lib/libcuvslam.so'),
                    boost_thread_sha256=sha(boost/'lib/libboost_thread.so'),
                    cuda_runtime_sha256=sha(cuda/'lib/libcudart.so'),
                    setup_sha256=sha(setup), underlay_sha256=sha(base_setup),
                    preset_sha256=sha(install_dir/'share/visual_odometry/config/estimator.yaml'),
                    adapter_sha256=sha(install_dir/'lib/visual_odometry/odometry_adapter'))
    (prefix/'manifest.json').write_text(json.dumps(manifest, indent=2, sort_keys=True)+'\n')
    print(f'Installed workstation ROS odometry in {prefix}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('detector', 'isaac', 'prefix', 'work', 'cache'):
        parser.add_argument('--'+key, required=True, type=Path)
    parser.add_argument('--wrapper-source', type=Path, help='Existing pinned checkout with cuvslam submodule')
    parser.add_argument('--vision-source', type=Path, help='Existing vision_opencv checkout containing the pinned commit')
    parser.add_argument('--jobs', type=int, default=3)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    install(args)
