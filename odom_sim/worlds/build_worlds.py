"""Write the Gazebo worlds ENV-A…H as SDF: `python3 -m odom_sim.worlds.build_worlds OUT_DIR`.

Primitives only (no downloaded models). Sizes and layouts are asset choices that show the LiDAR
feature of each row of the spec table "Môi trường"; no threshold depends on them. Physics, magnetic
field and geodetic origin are copied from PX4-gazebo-models `worlds/default.sdf` @ a15af96 (the
step is 1 ms, not 4 ms: WP-M0-10), for PX4 SITL,
which loads the sensor plugins from its own `server.config`. Not yet run together with PX4.
Moving objects and sensor disturbances are not modelled here.
"""
import math
import pathlib
import random
import sys
import xml.etree.ElementTree as ET

_HEADER = """
<physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor>
<real_time_update_rate>1000</real_time_update_rate></physics>
<gravity>0 0 -9.8</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
<atmosphere type="adiabatic"/>
<light name="sun" type="directional"><pose>0 0 500 0 0 0</pose><direction>0.001 0.625 -0.78</direction>
<diffuse>0.9 0.9 0.9 1</diffuse><cast_shadows>true</cast_shadows></light>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model>
<world_frame_orientation>ENU</world_frame_orientation><latitude_deg>47.397971057728974</latitude_deg>
<longitude_deg>8.546163739800146</longitude_deg><elevation>488</elevation></spherical_coordinates>
"""
TAKEOFF_CLEAR_M = 3.0  # no object comes closer than this (horizontally) to the take-off point


def _model(name, pose, geometry, visible=True, solid=True):
    model = ET.Element('model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(f'{v:g}' for v in pose)
    link = ET.SubElement(model, 'link', name='link')
    for tag, wanted in (('collision', solid), ('visual', visible)):
        if wanted:
            ET.SubElement(ET.SubElement(link, tag, name=tag), 'geometry').append(ET.fromstring(geometry))
    return model


def box(name, x, y, z, sx, sy, sz, **kw):
    return _model(name, (x, y, z, 0, 0, 0), f'<box><size>{sx:g} {sy:g} {sz:g}</size></box>', **kw)


def cylinder(name, x, y, z, radius, length, roll=0.0, pitch=0.0):
    geometry = f'<cylinder><radius>{radius:g}</radius><length>{length:g}</length></cylinder>'
    return _model(name, (x, y, z, roll, pitch, 0), geometry)


def ground(**kw):
    return _model('ground', (0, 0, -0.05, 0, 0, 0), '<box><size>1000 1000 0.1</size></box>', **kw)


def power_line():  # A: sparse poles and thin wires; x, y, yaw are weak between two poles
    models = [ground()]
    models += [cylinder(f'pole_{i}', 50 * i, 8, 6, 0.15, 12) for i in range(6)]
    models += [cylinder(f'wire_{i}', 125, 8, z, 0.01, 250, pitch=1.5708) for i, z in enumerate((11, 12))]
    return models


def city():  # B: many planes along a street
    heights = (30, 45, 60, 36, 52, 40)
    return [ground()] + [
        box(f'building_{s}_{i}', 22 * i - 20, side * 22, h / 2, 16, 14, h)
        for s, side in enumerate((1, -1)) for i, h in enumerate(heights)]


def open_field():  # C: only a few far surfaces
    far = ((70, 20), (-40, 75), (30, -85))
    return [ground()] + [box(f'shed_{i}', x, y, 2, 8, 5, 4) for i, (x, y) in enumerate(far)]


def river():  # D: the water gives no LiDAR return (no visual); the banks are far
    models = [ground(visible=False), box('pad', 0, 0, 0.05, 3, 3, 0.1)]
    return models + [box(f'bank_{i}', 0, s * 60, 1.5, 300, 6, 3) for i, s in enumerate((1, -1))]


def forest_edge():  # E: trunks and canopies on one side (static: no wind)
    rng = random.Random(9)
    models = [ground()]
    for i in range(48):
        x, y = 5 * (i % 12) - 20 + rng.uniform(-1.5, 1.5), 10 + 5 * (i // 12) + rng.uniform(-1.5, 1.5)
        models.append(cylinder(f'trunk_{i}', x, y, 2, 0.25, 4))
        models.append(_model(f'canopy_{i}', (x, y, 5, 0, 0, 0), '<sphere><radius>1.8</radius></sphere>'))
    return models


def plant():  # F: identical tanks and frames on a regular grid, so matching can alias
    models = [ground()]
    models += [cylinder(f'tank_{i}_{j}', 12 * i + 10, 12 * j - 18, 5, 4, 10)
               for i in range(4) for j in range(4)]
    return models + [box(f'gantry_{i}', 12 * i + 4, 0, 11, 0.4, 48, 0.4) for i in range(5)]


def facade():  # G: a tall wall to climb and descend beside, with ledges as features
    models = [ground(), box('facade', 12, 0, 30, 2, 30, 60)]
    return models + [box(f'ledge_{i}', 10.8, (i % 3 - 1) * 6, 4 * i + 3, 0.4, 3, 0.3) for i in range(14)]


def pads():  # H: take-off and landing pads at different heights, low clutter close by
    models = [ground(), box('pad_low', 0, 0, 0.05, 3, 3, 0.1), box('pad_high', 15, 0, 1.5, 4, 4, 3)]
    return models + [box(f'crate_{i}', x, y, 0.4, 0.8, 0.8, 0.8)
                     for i, (x, y) in enumerate(((4, 3), (-3.5, 4), (5, -4), (-4, -3)))]


ENVIRONMENTS = {
    'env_a': (power_line, ('pole', 'wire')), 'env_b': (city, ('building',)),
    'env_c': (open_field, ('shed',)), 'env_d': (river, ('bank',)),
    'env_e': (forest_edge, ('trunk', 'canopy')), 'env_f': (plant, ('tank', 'gantry')),
    'env_g': (facade, ('facade', 'ledge')), 'env_h': (pads, ('pad_high', 'crate')),
}


def world_sdf(name: str) -> str:
    root = ET.Element('sdf', version='1.9')
    world = ET.SubElement(root, 'world', name=name)  # PX4 needs world name == file name
    world.extend(ET.fromstring(f'<header>{_HEADER}</header>'))
    world.extend(ENVIRONMENTS[name][0]())
    ET.indent(root)
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def _distance_to_origin_m(model) -> float:
    """Horizontal distance from the take-off point to the model's footprint (our primitives only)."""
    x, y, _, _, pitch, _ = (float(v) for v in model.findtext('pose', '0 0 0 0 0 0').split())
    hx = hy = 0.0
    if (size := model.find('.//box/size')) is not None:
        hx, hy = (float(v) / 2 for v in size.text.split()[:2])
    elif (radius := model.findtext('.//radius')) is not None:
        hx = hy = float(radius)
        if pitch:  # a cylinder laid along x
            hx = float(model.findtext('.//length')) / 2
    return math.hypot(max(abs(x) - hx, 0.0), max(abs(y) - hy, 0.0))


def check_world(name: str, text: str) -> list[str]:
    """Problems of one world: PX4 header, environment features, clear take-off point."""
    world = ET.fromstring(text).find('world')
    if world is None or world.get('name') != name:
        return [f'world name is not {name}']
    problems = [f'missing {tag}' for tag in ('physics', 'magnetic_field', 'spherical_coordinates')
                if world.find(tag) is None]
    names = [m.get('name') for m in world.findall('model')]
    problems += [f'missing feature {f}' for f in ENVIRONMENTS[name][1]
                 if not any(n.startswith(f) for n in names)]
    for model in world.findall('model'):
        flat = model.get('name') in ('ground', 'pad', 'pad_low')
        if not flat and _distance_to_origin_m(model) < TAKEOFF_CLEAR_M:
            problems.append(f'{model.get("name")} is on the take-off point')
    return problems


def write_worlds(out_dir: pathlib.Path) -> list[pathlib.Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [out_dir / f'{name}.sdf' for name in ENVIRONMENTS]
    for path in paths:
        path.write_text(world_sdf(path.stem))
    return paths


if __name__ == '__main__':
    print('\n'.join(str(p) for p in write_worlds(pathlib.Path(sys.argv[1]))))
