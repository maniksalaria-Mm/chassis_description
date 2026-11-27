#!/usr/bin/env python3
"""Save the current SLAM map where navigation will find it - no rebuild needed.

    ros2 run chassis_description save_map              # -> maps/<world>_map.yaml/.pgm
                                                       #    (college_map, house_map ...)
    ros2 run chassis_description save_map my_map       # -> maps/my_map.yaml/.pgm

The map is written to
  1. the installed package  (install/chassis_description/share/chassis_description/maps)
     so navigation.launch.py uses it straight away, and
  2. the source package     (src/.../chassis_description/maps), if it can be found,
     so it survives the next colcon build.
"""
import shutil
import subprocess
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from chassis_description.world_info import DEFAULT_WORLD, map_name, running_world

PKG = 'chassis_description'


def find_source_maps_dir(share: Path):
    """install/<pkg>/share/<pkg>  ->  <ws>/src/**/<pkg>/maps"""
    try:
        ws = share.parents[3]
    except IndexError:
        return None
    src = ws / 'src'
    if not src.is_dir():
        return None
    for pkg_xml in src.rglob('package.xml'):
        try:
            if f'<name>{PKG}</name>' in pkg_xml.read_text():
                return pkg_xml.parent / 'maps'
        except OSError:
            continue
    return None


def main():
    world = running_world() or DEFAULT_WORLD
    default_name = map_name(world)
    name = next((a for a in sys.argv[1:] if not a.startswith('-')), default_name)
    name = name[:-5] if name.endswith('.yaml') else name

    share = Path(get_package_share_directory(PKG))
    install_maps = share / 'maps'
    install_maps.mkdir(parents=True, exist_ok=True)
    target = install_maps / name

    print(f'Saving the map from /map to {target}.yaml / .pgm ...', flush=True)
    cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(target),
           '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0']
    result = subprocess.run(cmd)
    yaml_file, pgm_file = target.with_suffix('.yaml'), target.with_suffix('.pgm')
    if result.returncode != 0 or not yaml_file.is_file() or not pgm_file.is_file():
        print('\nERROR: could not save the map. Is mapping (or navigation with slam:=true) running?')
        sys.exit(1)

    saved = [str(install_maps)]
    src_maps = find_source_maps_dir(share)
    if src_maps is not None and src_maps.resolve() != install_maps.resolve():
        src_maps.mkdir(parents=True, exist_ok=True)
        shutil.copy2(yaml_file, src_maps / yaml_file.name)
        shutil.copy2(pgm_file, src_maps / pgm_file.name)
        saved.append(str(src_maps))

    print('\nMap saved to:\n  ' + '\n  '.join(saved))
    if name == default_name:
        w = '' if map_name(DEFAULT_WORLD) == name else f' world:={name[:-4]}.world'
        print(f'\nNavigate on it:  ros2 launch chassis_description navigation.launch.py{w}')
    else:
        print(f'\nNavigate on it:  ros2 launch chassis_description navigation.launch.py map:={yaml_file}')


if __name__ == '__main__':
    main()
