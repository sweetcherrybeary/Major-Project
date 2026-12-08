"""Tests for tools/make_world.py and tools/check_widths.py (work package B1)."""

import importlib.util
import math
from pathlib import Path
import xml.etree.ElementTree as ElementTree

import pytest

PACKAGE_DIR = Path(__file__).resolve().parent.parent
BUILDING = PACKAGE_DIR / 'config' / 'building.yaml'
WORLD = PACKAGE_DIR / 'worlds' / 'tour_building.sdf'


def _load_tool(name):
    """Import a script from tools/ as a module."""
    spec = importlib.util.spec_from_file_location(name, PACKAGE_DIR / 'tools' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


make_world = _load_tool('make_world')
check_widths = _load_tool('check_widths')


@pytest.fixture(scope='module')
def building():
    """Return the building file as a dict."""
    return make_world.load_building(BUILDING)


def _models(sdf_text):
    """Return {model name: model element} for an SDF string."""
    world = ElementTree.fromstring(sdf_text).find('world')
    return world, {m.get('name'): m for m in world.findall('model')}


def test_world_name_matches_file_name(building):
    """The world name must equal the file stem, or the sensor bridges break."""
    world, _ = _models(make_world.build_sdf(building, 'tour_building'))
    assert world.get('name') == 'tour_building'


def test_every_wall_is_a_tall_solid_box(building):
    """Every wall in the YAML becomes a static box with collision, taller than the lidar."""
    _, models = _models(make_world.build_sdf(building, 'tour_building'))
    for wall in building['walls']:
        model = models[wall['id']]
        assert model.find('static').text == 'true'
        size = [float(v) for v in model.find('link/collision/geometry/box/size').text.split()]
        rect = wall['rect']
        assert size[0] == pytest.approx(rect[2] - rect[0])
        assert size[1] == pytest.approx(rect[3] - rect[1])
        assert size[2] >= 0.5
        pose = [float(v) for v in model.find('pose').text.split()]
        assert pose[0] == pytest.approx((rect[0] + rect[2]) / 2.0)
        assert pose[1] == pytest.approx((rect[1] + rect[3]) / 2.0)


def test_stop_markers_have_no_collision(building):
    """Stop markers are visual only and float above every sensor."""
    _, models = _models(make_world.build_sdf(building, 'tour_building'))
    for stop in building['stops']:
        model = models[f'stop_{stop["id"]}']
        assert model.find('link/collision') is None
        pose = [float(v) for v in model.find('pose').text.split()]
        assert pose[0] == pytest.approx(stop['x'])
        assert pose[5] == pytest.approx(stop['yaw'])
        # Off the floor: a floor disc reads as a cliff to the Create 3 sensors.
        assert pose[2] >= 0.5


def test_block_option_adds_a_wall(building):
    """--block adds the segment's blockage rectangle as an extra wall."""
    _, models = _models(make_world.build_sdf(building, 'tb', blocked=['H_X']))
    assert 'block_H_X' in models
    with pytest.raises(ValueError):
        make_world.build_sdf(building, 'tb', blocked=['NOPE'])


def test_committed_world_is_up_to_date(building):
    """worlds/tour_building.sdf must be regenerated after building.yaml changes."""
    expected = make_world.build_sdf(building, 'tour_building')
    assert WORLD.read_text(encoding='utf-8') == expected, \
        'run: python3 tools/make_world.py'


def test_geometry_has_no_problems(building):
    """Stops and spawn pose are clear of walls; walls are inside the bounds."""
    assert make_world.check_geometry(building) == []


def test_halls_do_not_trigger_avoid_or_escape(building):
    """Driving near the centerline of any hall never brings a wall within 1 ft."""
    mount, detector = check_widths.load_detector(PACKAGE_DIR / 'config' / 'params.yaml')
    results = check_widths.run_check(building, mount, detector)
    triggering = {label: r for label, r in results.items() if r[1] > 0}
    assert triggering == {}


def test_width_check_sees_a_blockage(building):
    """The simulated scan does see a wall across the hall right in front of the robot."""
    mount, detector = check_widths.load_detector(PACKAGE_DIR / 'config' / 'params.yaml')
    seg = next(s for s in building['segments'] if s['id'] == 'H_X')
    rects = [w['rect'] for w in building['walls']] + [seg['block']]
    # Robot in H_X facing north, 0.4 m south of the blockage's near face.
    pose = (6.0, seg['block'][1] - 0.4, math.pi / 2.0)
    assert detector.is_near(check_widths.nearest_clearance(pose, rects, mount, detector))


def test_ray_rect_distance():
    """Slab ray cast: hit, miss and start-inside cases."""
    rect = [1.0, -1.0, 2.0, 1.0]
    assert check_widths.ray_rect_distance(0.0, 0.0, 1.0, 0.0, rect) == pytest.approx(1.0)
    assert check_widths.ray_rect_distance(0.0, 0.0, -1.0, 0.0, rect) == math.inf
    assert check_widths.ray_rect_distance(1.5, 0.0, 1.0, 0.0, rect) == 0.0
