"""lane_height_check (scensim issue 180, option 3, I2): a raw lidar point on a road lanelet that
stands more than h above the map's road is an obstacle point; groups of them that persist are
published for the motion velocity planner, whose obstacle_stop stops for them. These tests
use synthetic maps and clouds, no ROS, except the node test at the end."""

import importlib.machinery
import importlib.util
import math
import time
from pathlib import Path

import numpy as np
import pytest

PROFILE = Path(__file__).resolve().parent.parent / "autoware_sim_profile"


def module():
    path = PROFILE / "scripts" / "lane_height_check"
    loader = importlib.machinery.SourceFileLoader("lane_height_check", str(path))
    spec = importlib.util.spec_from_loader("lane_height_check", loader)
    m = importlib.util.module_from_spec(spec)
    loader.exec_module(m)
    return m


L = module()


# --- no rclpy node outlives its test (scensim issue 246) -------------------------------------
# A node left undestroyed is cyclic garbage (its subscriptions hold its bound methods), so its
# rcl entities were finalized by whichever later garbage collection ran, in any thread, mid
# another test's executor run: the most plausible cause of issue 246's segfault mid-GC.

def nodes_left_over():
    """The rclpy nodes alive and not destroyed, found without collecting them first."""
    import gc
    import sys
    node_mod = sys.modules.get("rclpy.node")
    if node_mod is None:
        return []
    from rclpy.exceptions import InvalidHandle

    def undestroyed(n):
        try:
            with n.handle:
                return True
        except InvalidHandle:
            return False
    return [o for o in gc.get_objects() if isinstance(o, node_mod.Node) and undestroyed(o)]


@pytest.fixture(autouse=True)
def no_node_left_over():
    yield
    left = nodes_left_over()
    names = sorted(n.get_name() for n in left)
    for n in left:   # the next test starts clean either way
        n.destroy_node()
    del left
    assert not names, f"rclpy nodes left undestroyed by this test: {names}"


def ros_down(scope):
    """A test's rclpy objects down before its rclpy.shutdown (scensim issue 246): its executors
    shut down, then its nodes destroyed, whatever the test got to before it ended."""
    import rclpy.executors
    import rclpy.node
    objs = list(scope.values())
    for o in objs:
        if isinstance(o, rclpy.executors.Executor):
            o.shutdown(timeout_sec=1.0)
    for o in objs:
        if isinstance(o, rclpy.node.Node):
            o.destroy_node()


# --- synthetic maps --------------------------------------------------------------------------

def write_osm(path, lanelets):
    """lanelets: [(subtype, left [(x, y)], right [(x, y)])] in local coordinates."""
    nodes, ways, rels, nid = [], [], [], 1
    for k, (subtype, left, right) in enumerate(lanelets):
        ids = []
        for line in (left, right):
            refs = []
            for x, y in line:
                nodes.append(f'<node id="{nid}" lat="0" lon="0"><tag k="local_x" v="{x}"/>'
                             f'<tag k="local_y" v="{y}"/><tag k="ele" v="0"/></node>')
                refs.append(nid)
                nid += 1
            wid = 100000 + len(ways)
            ways.append(f'<way id="{wid}">' + "".join(f'<nd ref="{r}"/>' for r in refs)
                        + '<tag k="type" v="line_thin"/></way>')
            ids.append(wid)
        rels.append(f'<relation id="{200000 + k}"><member type="way" role="left" ref="{ids[0]}"/>'
                    f'<member type="way" role="right" ref="{ids[1]}"/>'
                    f'<tag k="type" v="lanelet"/><tag k="subtype" v="{subtype}"/></relation>')
    path.write_text('<?xml version="1.0"?>\n<osm version="0.6">' + "".join(nodes + ways + rels)
                    + "</osm>\n")


def write_pcd(path, pts):
    pts = np.asarray(pts, np.float32)
    head = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n")
    path.write_bytes(head.encode() + pts.tobytes())


def road(x0, x1, y0, y1, z=lambda x, y: 0.0 * x, step=0.2):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    xs, ys = xs.ravel(), ys.ravel()
    return np.c_[xs, ys, z(xs, ys)]


def straight_map(tmp_path, z=lambda x, y: 0.0 * x, tiles=False):
    """A straight two-lane road along +x, 0 to 100 m, lanes |y| < 3.5, and a walkway beside."""
    xs = [float(x) for x in range(0, 101, 10)]
    write_osm(tmp_path / "lanelet2_map.osm", [
        ("road", [(x, 3.5) for x in xs], [(x, 0.0) for x in xs]),
        ("road", [(x, 0.0) for x in xs], [(x, -3.5) for x in xs]),
        ("walkway", [(x, 6.0) for x in xs], [(x, 3.5) for x in xs]),
    ])
    pts = road(-5, 105, -8, 8, z)
    if tiles:
        d = tmp_path / "pointcloud_map.pcd"
        d.mkdir()
        meta = ["x_resolution: 100.0", "y_resolution: 100.0"]
        cell = np.floor(pts[:, :2] / 100.0).astype(int)
        for i, j in sorted(set(map(tuple, cell))):
            k = (cell[:, 0] == i) & (cell[:, 1] == j)
            write_pcd(d / f"m_{i}_{j}.pcd", pts[k])
            meta.append(f"m_{i}_{j}.pcd: [{i * 100}, {j * 100}]")
        (tmp_path / "pointcloud_map_metadata.yaml").write_text("\n".join(meta) + "\n")
    else:
        write_pcd(tmp_path / "pointcloud_map.pcd", pts)
    return tmp_path


def box(cx, cy, size, height, z0=0.0, step=0.04):
    """A lidar's view of a box: its top and its near (-x) face, as points."""
    xs, ys = np.meshgrid(np.arange(cx - size / 2, cx + size / 2, step),
                         np.arange(cy - size / 2, cy + size / 2, step))
    top = np.c_[xs.ravel(), ys.ravel(), np.full(xs.size, z0 + height)]
    ys2, zs = np.meshgrid(np.arange(cy - size / 2, cy + size / 2, step),
                          np.arange(z0, z0 + height, step))
    face = np.c_[np.full(ys2.size, cx - size / 2), ys2.ravel(), zs.ravel()]
    return np.r_[top, face]


VEHICLE = {"wheel_base": 3.005, "front_overhang": 0.807, "rear_overhang": 0.98,
           "wheel_tread": 1.667, "left_overhang": 0.248, "right_overhang": 0.248}


def checker(map_dir, clearance=0.138):
    return L.LaneHeightCheck(str(map_dir), L.Settings.from_vehicle(VEHICLE, clearance))


def quat(yaw=0.0, pitch=0.0, roll=0.0):
    """(qx, qy, qz, qw) of a ZYX rotation: yaw about z, then pitch about y, then roll about x
    (ROS: a positive pitch is nose down)."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rot(yaw=0.0, pitch=0.0, roll=0.0):
    """The same rotation as a matrix, built here apart from the node's code."""
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def pose(x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0):
    """base_link in the map as the node takes it from the EKF: position, then quaternion."""
    return (x, y, z) + quat(yaw, pitch, roll)


def seen_from(pts_map, x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0):
    """Map points as the car's lidar gives them: in base_link, which tilts with the car."""
    return (np.asarray(pts_map, float) - [x, y, z]) @ rot(yaw, pitch, roll)


POSE0 = pose()  # base_link at the map's origin, level, heading +x


# --- the threshold ---------------------------------------------------------------------------

def test_the_threshold_is_the_clearance_less_a_margin_with_a_floor():
    assert L.threshold(0.138) == pytest.approx(0.098)
    assert L.threshold(0.03) == pytest.approx(0.05)     # MuSHR nano: the floor
    assert L.threshold(0.09) == pytest.approx(0.05)
    assert L.threshold(0.20, margin=0.05, floor=0.05) == pytest.approx(0.15)


# --- the lanelets ----------------------------------------------------------------------------

def test_only_road_lanelets_are_the_carriageway(tmp_path):
    straight_map(tmp_path)
    lanes = L.Lanes.from_osm(str(tmp_path / "lanelet2_map.osm"))
    inside = lanes.contains(np.array([[50.0, 1.0], [50.0, -3.0], [50.0, 5.0], [120.0, 0.0]]))
    assert inside.tolist() == [True, True, False, False]


def test_a_curved_lanelet_holds_its_arc_not_its_chord(tmp_path):
    a = np.radians(np.arange(0, 91, 5))
    left = [(30 * math.cos(t), 30 * math.sin(t)) for t in a]
    right = [(26.5 * math.cos(t), 26.5 * math.sin(t)) for t in a]
    write_osm(tmp_path / "lanelet2_map.osm", [("road", left, right)])
    lanes = L.Lanes.from_osm(str(tmp_path / "lanelet2_map.osm"))
    on_arc = (28.25 * math.cos(math.radians(45)), 28.25 * math.sin(math.radians(45)))
    on_chord = (0.5 * (28.25 + 0.0), 0.5 * (0.0 + 28.25))   # inside the chord, off the road
    assert lanes.contains(np.array([on_arc, on_chord])).tolist() == [True, False]


# --- the height above the map ----------------------------------------------------------------

def test_a_flat_road_makes_no_obstacle_and_a_15_cm_box_does(tmp_path):
    c = checker(straight_map(tmp_path))
    cloud = np.r_[road(2, 30, -3, 3), box(15.0, 1.0, 0.3, 0.15)]
    pts = c.obstacle_points(cloud, POSE0)
    assert len(pts) > 0
    assert np.all(np.abs(pts[:, 0] - 15.0) < 0.3) and np.all(np.abs(pts[:, 1] - 1.0) < 0.3)


def test_an_8_cm_box_is_under_the_model3s_threshold(tmp_path):
    c = checker(straight_map(tmp_path))
    assert len(c.obstacle_points(box(15.0, 1.0, 0.3, 0.08), POSE0)) == 0
    # with the 0.05 m floor (a low car) it is an obstacle
    low = checker(tmp_path, clearance=0.03)
    assert len(low.obstacle_points(box(15.0, 1.0, 0.3, 0.08), POSE0)) > 0


def test_a_grade_and_a_crown_are_not_obstacles(tmp_path):
    z = lambda x, y: 0.10 * x - 0.02 * np.abs(y)   # 10 % grade, 2 % crown
    c = checker(straight_map(tmp_path, z))
    cloud = road(2, 30, -3.4, 3.4, z)
    assert len(c.obstacle_points(cloud, POSE0)) == 0
    rock = box(15.0, 1.0, 0.3, 0.15, z0=float(z(15.0, 1.0)))
    assert len(c.obstacle_points(np.r_[cloud, rock], POSE0)) > 0


def test_a_car_pitched_on_a_grade_sees_no_obstacle_on_it(tmp_path):
    """Scensim issue 201: base_link tilts with the car, so on a grade the lidar sees the road
    ahead about level; placed by yaw alone, a downhill road rose r sin(pitch) above the map
    and became an obstacle from about 1 m ahead. Uphill, a rock had to stand that much higher."""
    for g in (0.10, -0.10):                         # uphill, downhill along +x
        tmp = tmp_path / f"g{g}"
        tmp.mkdir()
        z = lambda x, y, g=g: g * x
        c = checker(straight_map(tmp, z))
        car = dict(x=10.0, y=1.0, z=10.0 * g, pitch=-math.atan(g))   # on the road, nose with it
        ahead = road(12, 40, -3.4, 3.4, z)
        assert len(c.obstacle_points(seen_from(ahead, **car), pose(**car))) == 0, g
        rock = box(25.0, 1.0, 0.3, 0.15, z0=float(z(25.0, 1.0)))
        pts = c.obstacle_points(seen_from(np.r_[ahead, rock], **car), pose(**car))
        assert len(pts) > 0 and np.all(np.abs(pts[:, 0] - 25.0) < 0.3), g


def test_a_car_rolled_on_a_cross_slope_sees_no_obstacle_on_it(tmp_path):
    z = lambda x, y: 0.05 * y                       # 5 % across, rising to the left
    c = checker(straight_map(tmp_path, z))
    car = dict(x=10.0, y=1.0, z=0.05, roll=math.atan(0.05))
    ahead = road(12, 40, -3.4, 3.4, z)
    assert len(c.obstacle_points(seen_from(ahead, **car), pose(**car))) == 0
    rock = box(25.0, -2.0, 0.3, 0.15, z0=float(z(25.0, -2.0)))
    assert len(c.obstacle_points(seen_from(np.r_[ahead, rock], **car), pose(**car))) > 0


def test_a_turned_car_on_a_grade_is_placed_by_the_whole_rotation(tmp_path):
    """Yaw, then pitch: a car heading -x down a road that falls along -x (so uphill behind it)
    is nose down; the order of the rotations decides where its points land."""
    z = lambda x, y: 0.08 * x
    c = checker(straight_map(tmp_path, z))
    car = dict(x=60.0, y=-1.0, z=4.8, yaw=math.pi, pitch=math.atan(0.08))
    ahead = road(20, 58, -3.4, 3.4, z)
    assert len(c.obstacle_points(seen_from(ahead, **car), pose(**car))) == 0
    rock = box(45.0, -1.0, 0.3, 0.15, z0=float(z(45.0, -1.0)))
    pts = c.obstacle_points(seen_from(np.r_[ahead, rock], **car), pose(**car))
    assert len(pts) > 0 and np.all(np.abs(pts[:, 0] - 45.0) < 0.3)


def test_points_return_to_base_link_by_the_inverse_rotation():
    """The published cloud is in base_link with the input's stamp: the map points go back by
    the same pose, pitched and rolled too."""
    car = dict(x=5.0, y=-2.0, z=0.7, yaw=0.6, pitch=0.05, roll=-0.03)
    local = np.array([[12.0, 1.0, 0.2], [20.0, -0.5, 0.1]])
    m = L.to_map(local, pose(**car))
    assert np.allclose(m, local @ rot(car["yaw"], car["pitch"], car["roll"]).T
                       + [car["x"], car["y"], car["z"]])
    assert np.allclose(L.to_base_link(m, pose(**car)), local)


def test_points_off_the_lanelets_are_ignored(tmp_path):
    c = checker(straight_map(tmp_path))
    assert len(c.obstacle_points(box(15.0, 5.0, 0.3, 0.30), POSE0)) == 0     # on the walkway
    assert len(c.obstacle_points(box(15.0, 9.0, 0.3, 0.30), POSE0)) == 0     # off the map


def switchback_map(tmp_path):
    """The car's road along +x at z 0 (two lanes, |y| < 3.5), and two other legs of the same
    road beside it on the slope: one 10 m above (y 10 to 17), one 10 m below (y -17 to -10).
    Haruna's switchbacks put such legs inside the check's 30 m (scensim issue 180, CL_NpH1)."""
    xs = [float(x) for x in range(0, 101, 10)]
    write_osm(tmp_path / "lanelet2_map.osm", [
        ("road", [(x, 3.5) for x in xs], [(x, 0.0) for x in xs]),
        ("road", [(x, 0.0) for x in xs], [(x, -3.5) for x in xs]),
        ("road", [(x, 17.0) for x in xs], [(x, 10.0) for x in xs]),
        ("road", [(x, -10.0) for x in xs], [(x, -17.0) for x in xs]),
    ])
    pts = np.r_[road(-5, 105, -4, 4), road(-5, 105, 9.5, 17.5, lambda x, y: 0.0 * x + 10.0),
                road(-5, 105, -17.5, -9.5, lambda x, y: 0.0 * x - 10.0)]
    write_pcd(tmp_path / "pointcloud_map.pcd", pts)
    return tmp_path


def test_a_rock_on_a_leg_10_m_above_or_below_the_car_is_ignored(tmp_path):
    c = checker(switchback_map(tmp_path))
    assert len(c.obstacle_points(box(15.0, 13.0, 0.3, 0.30, z0=10.0), POSE0)) == 0     # above
    assert len(c.obstacle_points(box(15.0, -13.0, 0.3, 0.30, z0=-10.0), POSE0)) == 0   # below
    # and the legs' own road surface, seen at grazing range, is no obstacle either
    legs = np.r_[road(2, 30, 10.5, 16.5, lambda x, y: 0.0 * x + 10.12),
                 road(2, 30, -16.5, -10.5, lambda x, y: 0.0 * x - 9.88)]
    assert len(c.obstacle_points(legs, POSE0)) == 0


def test_a_rock_in_the_adjacent_lane_at_the_cars_height_still_counts(tmp_path):
    c = checker(switchback_map(tmp_path))
    pts = c.obstacle_points(box(15.0, -1.75, 0.3, 0.15), POSE0)
    assert len(pts) > 0 and np.all(np.abs(pts[:, 1] + 1.75) < 0.3)


def test_the_band_is_a_setting(tmp_path):
    c = checker(switchback_map(tmp_path))
    assert c.s.band == 3.0
    wide = L.LaneHeightCheck(str(tmp_path), L.Settings.from_vehicle(VEHICLE, 0.138, band=12.0,
                                                                     reach=14.0))  # the leg, 13 m aside
    assert len(wide.obstacle_points(box(15.0, 13.0, 0.3, 0.30, z0=10.0), POSE0)) > 0


def test_a_car_pitched_on_harunas_grade_still_sees_its_own_road_ahead(tmp_path):
    """Haruna's steepest (pitch p99 4.82 deg, issue 201: an 8.4 % grade), both ways: a rock 28 m
    ahead stands 2.5 m above or below the car and is still inside the band."""
    g0 = math.tan(math.radians(4.82))
    for g in (g0, -g0):
        tmp = tmp_path / f"g{g:+.3f}"
        tmp.mkdir()
        z = lambda x, y, g=g: g * x
        c = checker(straight_map(tmp, z))
        car = dict(x=10.0, y=1.0, z=10.0 * g, pitch=-math.atan(g))
        ahead = road(12, 40, -3.4, 3.4, z)
        assert len(c.obstacle_points(seen_from(ahead, **car), pose(**car))) == 0, g
        rock = box(38.0, 1.0, 0.3, 0.15, z0=float(z(38.0, 1.0)))
        pts = c.obstacle_points(seen_from(np.r_[ahead, rock], **car), pose(**car))
        assert len(pts) > 0 and np.all(np.abs(pts[:, 0] - 38.0) < 0.3), g


def flat_legs_map(tmp_path):
    """Four lanes at the car's height, |y| < 7 (the car's, the next one either side), and
    another leg of the road 12 m to the side at the same height: near a hairpin, where Haruna's
    legs converge in height (scensim issue 180: what the height band left, 10 to 16 m aside)."""
    xs = [float(x) for x in range(0, 101, 10)]
    write_osm(tmp_path / "lanelet2_map.osm", [
        ("road", [(x, 7.0) for x in xs], [(x, 3.5) for x in xs]),
        ("road", [(x, 3.5) for x in xs], [(x, 0.0) for x in xs]),
        ("road", [(x, 0.0) for x in xs], [(x, -3.5) for x in xs]),
        ("road", [(x, -3.5) for x in xs], [(x, -7.0) for x in xs]),
        ("road", [(x, 15.0) for x in xs], [(x, 9.0) for x in xs]),
    ])
    write_pcd(tmp_path / "pointcloud_map.pcd", np.r_[road(-5, 105, -7.5, 7.5),
                                                     road(-5, 105, 8.5, 15.5)])
    return tmp_path


def test_a_rock_in_the_lane_beside_at_3_5_m_counts_on_either_side(tmp_path):
    c = checker(flat_legs_map(tmp_path))
    for y in (3.5, -3.5):
        pts = c.obstacle_points(box(15.0, y, 0.3, 0.15), POSE0)
        assert len(pts) > 0 and np.all(np.abs(pts[:, 1] - y) < 0.3), y


def test_a_rock_on_a_leg_12_m_aside_at_the_cars_height_is_ignored(tmp_path):
    c = checker(flat_legs_map(tmp_path))
    assert len(c.obstacle_points(box(15.0, 12.0, 0.3, 0.30), POSE0)) == 0
    assert c.s.reach == 6.0
    wide = L.LaneHeightCheck(str(tmp_path), L.Settings.from_vehicle(VEHICLE, 0.138, reach=14.0))
    assert len(wide.obstacle_points(box(15.0, 12.0, 0.3, 0.30), POSE0)) > 0


def test_the_range_and_the_ego_box(tmp_path):
    c = checker(straight_map(tmp_path))
    assert len(c.obstacle_points(box(35.0, 1.0, 0.3, 0.3), POSE0)) == 0      # beyond 30 m
    assert len(c.obstacle_points(box(2.0, 0.0, 0.3, 0.3), POSE0)) == 0       # the ego's own body
    assert len(c.obstacle_points(box(-5.0, 1.0, 0.3, 0.3), POSE0)) == 0      # behind


def test_the_cloud_is_placed_by_the_pose(tmp_path):
    c = checker(straight_map(tmp_path))
    # base_link at x 40 heading +x, z 0.5 above the map frame's road (a cloud in base_link)
    rock = box(10.0, 0.0, 0.3, 0.15)                # 10 m ahead of the car, at map (50, 1)
    pts = c.obstacle_points(rock, pose(40.0, 1.0))
    assert len(pts) > 0 and np.all(np.abs(pts[:, 0] - 50.0) < 0.3)
    yawed = pose(40.0, 1.0, yaw=math.pi)            # facing -x: 10 m ahead is map x 30
    pts = c.obstacle_points(rock, yawed)
    assert len(pts) > 0 and np.all(np.abs(pts[:, 0] - 30.0) < 0.3)


def test_a_divided_map_reads_its_tiles(tmp_path):
    c = checker(straight_map(tmp_path, tiles=True))
    assert len(c.obstacle_points(box(15.0, 1.0, 0.3, 0.15), POSE0)) > 0
    assert len(c.obstacle_points(road(2, 30, -3, 3), POSE0)) == 0


# --- detections and persistence --------------------------------------------------------------

def test_a_detection_needs_n_points():
    pts = np.array([[10.0, 1.0, 0.2], [10.1, 1.0, 0.2]])
    assert L.detections(pts, cell=0.3, min_points=3) == []
    pts = np.r_[pts, [[10.2, 1.1, 0.2]]]
    assert len(L.detections(pts, cell=0.3, min_points=3)) == 1


def test_touching_cells_are_one_detection_and_apart_are_two():
    a = np.array([[10.0, 1.0, 0.2]] * 3 + [[10.35, 1.0, 0.2]] * 3)
    assert len(L.detections(a, cell=0.3, min_points=3)) == 1
    b = np.array([[10.0, 1.0, 0.2]] * 3 + [[12.0, 1.0, 0.2]] * 3)
    assert len(L.detections(b, cell=0.3, min_points=3)) == 2


def test_a_detection_is_published_from_its_third_consecutive_frame():
    t = L.Persistence(frames=3, radius=1.0)
    rock = np.array([[10.0, 1.0, 0.2]] * 3)
    assert len(t.update([rock])) == 0
    assert len(t.update([rock + [0.1, 0, 0]])) == 0
    assert len(t.update([rock + [0.2, 0, 0]])) == 3        # its points
    assert len(t.update([])) == 0                          # gone: dropped at once
    assert len(t.update([rock])) == 0                      # and starts over


def test_a_flicker_elsewhere_is_never_published():
    t = L.Persistence(frames=3, radius=1.0)
    out = [len(t.update([np.array([[10.0 + 5 * k, 1.0, 0.2]] * 3)])) for k in range(6)]
    assert out == [0] * 6


# --- holding a detection the ego mask hides (scensim issue 180, R180_B1) --------------------
#
# The node drops every point inside the ego box grown by EGO_MARGIN, its own body, and the roof
# lidar cannot see low points just past the bumper (the bonnet's shadow). A rock the car stops
# that close to disappears, obstacle_stop's pointcloud hold runs out, and the car drives over it.
# A published detection that vanishes just ahead of the car is held at its map position instead.

FRONT = 3.005 + 0.807            # VEHICLE's front bumper from base_link
SHADOW = 1.2                     # m past the bumper the lidar cannot see low points (the bonnet's
                                 # shadow: issue 182's blind zone ends 4.9 m from base_link)


def lidar_sees(local):
    """A base_link cloud as the roof lidar returns it: no low point in the bonnet's shadow."""
    local = np.asarray(local, float).reshape(-1, 3)
    hidden = (local[:, 0] > 0) & (local[:, 0] < FRONT + SHADOW) & (local[:, 2] < 0.5)
    return local[~hidden]


def rock_at(x, y, height=0.15):
    return box(x, y, 0.3, height)


def drive(c, poses, scene, frames_per_pose=1):
    """The node's loop over `poses` (pose() tuples), the lidar seeing `scene` (map points) from
    each; returns the published map points per frame."""
    persist, hold = L.Persistence(), L.MaskHold(c.s)
    out = []
    for p in poses:
        car = dict(zip(("x", "y", "z"), p[:3]))
        q = p[3:]
        yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q[3] * q[1] - q[2] * q[0]))))
        roll = math.atan2(2 * (q[3] * q[0] + q[1] * q[2]), 1 - 2 * (q[0] ** 2 + q[1] ** 2))
        cloud = lidar_sees(seen_from(scene, yaw=yaw, pitch=pitch, roll=roll, **car))
        for _ in range(frames_per_pose):
            out.append(L.step(c, persist, hold, cloud, p)[2])
    return out


def near(pts, x, y, r=0.3):
    return len(pts) > 0 and bool(np.all(np.hypot(pts[:, 0] - x, pts[:, 1] - y) < r))


def approach(rock_x, gaps, y=1.0):
    """base_link poses whose bumper stands `gaps` before the rock's near face (0.15 m before
    its centre)."""
    return [pose(rock_x - 0.15 - g - FRONT, y) for g in gaps]


def test_h1_a_rock_the_car_stops_at_stays_published_while_it_stands(tmp_path):
    c = checker(straight_map(tmp_path))
    rock = rock_at(40.0, 1.0)
    poses = approach(40.0, list(np.arange(10.0, 0.0, -0.25)) + [0.06]) + \
        approach(40.0, [0.06] * 100)
    out = drive(c, poses, rock)
    first = next(i for i, o in enumerate(out) if len(o))
    assert first < 10                                       # seen at range, as today
    stand = out[-100:]
    assert all(near(o, 40.0, 1.0) for o in stand), [len(o) for o in stand][:10]


def test_h2_backing_off_hands_the_rock_back_to_the_ordinary_check(tmp_path):
    c = checker(straight_map(tmp_path))
    rock = rock_at(40.0, 1.0)
    gaps = list(np.arange(10.0, 0.0, -0.25)) + [0.06] * 20 + list(np.arange(0.1, 2.6, 0.1))
    out = drive(c, approach(40.0, gaps), rock)
    i0 = next(i for i, o in enumerate(out) if len(o))
    assert all(near(o, 40.0, 1.0) for o in out[i0:]), [len(o) for o in out[i0:]]
    # no double count: the frame after backing off publishes no more points than one view
    # of the rock gives
    x_last = 40.0 - 0.15 - gaps[-1] - FRONT
    one_view = len(L.step(c, L.Persistence(), L.MaskHold(c.s),
                          lidar_sees(seen_from(rock, x=x_last, y=1.0)), pose(x_last, 1.0))[0])
    assert len(out[-1]) <= one_view


def test_h3_a_detection_never_published_is_not_held(tmp_path):
    c = checker(straight_map(tmp_path))
    rock = rock_at(40.0, 1.0)
    # the rock appears 2 frames before the car is on it (fewer than FRAMES): never published
    poses = approach(40.0, [1.0, 0.5, 0.06] + [0.06] * 20)
    scene_frames = [rock, rock] + [np.zeros((0, 3))] * 21
    persist, hold = L.Persistence(), L.MaskHold(c.s)
    out = []
    for p, sc in zip(poses, scene_frames):
        out.append(L.step(c, persist, hold, lidar_sees(seen_from(sc, x=p[0], y=p[1])), p)[2])
    assert all(len(o) == 0 for o in out)


def test_h4_the_cars_own_body_is_never_published(tmp_path):
    c = checker(straight_map(tmp_path))
    # points on the bonnet and the bumper, always inside the mask, every frame
    body = np.array([[FRONT - 0.3, 0.0, 0.6], [FRONT + 0.05, 0.5, 0.3], [FRONT + 0.1, -0.5, 0.25]])
    persist, hold = L.Persistence(), L.MaskHold(c.s)
    for k in range(50):
        p = pose(10.0 + 0.2 * k, 1.0)
        assert len(L.step(c, persist, hold, body, p)[2]) == 0


def test_h5_a_held_rock_is_kept_under_the_overhang_and_dropped_once_driven_over(tmp_path):
    """Behind the bumper but ahead of the front axle (gaps -0.5 and -1.0: the held points'
    centre 0.07 m ahead of the axle at -1.0) it is still held; at -2 and -3 the front wheels
    have passed it. Until scensim issue 180's live lap it was dropped behind the bumper."""
    c = checker(straight_map(tmp_path))
    rock = rock_at(40.0, 1.0)
    gaps = list(np.arange(10.0, 0.0, -0.25)) + [0.06] * 10 + [-0.5, -1.0, -2.0, -3.0]
    out = drive(c, approach(40.0, gaps), rock)
    assert near(out[-15], 40.0, 1.0)                        # held at 0.06 m
    assert near(out[-4], 40.0, 1.0) and near(out[-3], 40.0, 1.0)   # under the overhang
    assert all(len(o) == 0 for o in out[-2:])               # driven over: gone


def test_h6_a_rock_beside_the_cars_path_is_not_held(tmp_path):
    c = checker(straight_map(tmp_path))
    # 1.25 m left of the car's line: clear of its half width (1.08 m) but inside the mask's
    # margin (1.28 m), so it enters the mask's side as the car passes
    rock = rock_at(40.0, 2.25)
    poses = [pose(x, 1.0) for x in np.arange(20.0, 40.0, 0.4)]
    out = drive(c, poses, rock)
    beside = [(p, o) for p, o in zip(poses, out) if p[0] + FRONT > 40.0 + 0.3]
    assert beside
    for p, o in beside:     # only what the ordinary check still sees outside the mask
        loc = L.to_base_link(o, p)
        inside = (loc[:, 0] < FRONT + L.EGO_MARGIN) & (np.abs(loc[:, 1]) < c.s.half_width + L.EGO_MARGIN)
        assert not inside.any()


def test_h7_held_points_follow_the_whole_rotation(tmp_path):
    g = 0.08
    z = lambda x, y: g * x
    c = checker(straight_map(tmp_path, z))
    rock = rock_at(40.0, 1.0)
    rock[:, 2] += z(40.0, 1.0)
    xs = [40.0 - 0.15 - gap - FRONT for gap in list(np.arange(10.0, 0.0, -0.25)) + [0.06] * 30]
    poses = [pose(x, 1.0, g * x, pitch=-math.atan(g)) for x in xs]
    out = drive(c, poses, rock)
    assert all(near(o, 40.0, 1.0) for o in out[-30:])
    # and placed back into base_link by the same pose, it is where the lidar saw it
    last = L.to_base_link(out[-1], poses[-1])
    assert np.all(last[:, 0] > FRONT) and np.all(last[:, 0] < FRONT + 0.5)


# --- the node --------------------------------------------------------------------------------

def test_the_node_publishes_a_persistent_rock(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    straight_map(tmp_path)
    vi = tmp_path / "vehicle_info.param.yaml"
    vi.write_text("/**:\n  ros__parameters:\n" + "".join(
        f"    {k}: {v}\n" for k, v in VEHICLE.items()))
    body = tmp_path / "body.param.yaml"
    body.write_text("/**:\n  ros__parameters:\n    ground_clearance: 0.138\n")
    rclpy.init(args=["--ros-args", "-p", f"map_path:={tmp_path}",
                     "--params-file", str(vi), "--params-file", str(body)])
    try:
        node = L.Node()
        peer = rclpy.create_node("lane_height_check_test")
        got = []
        peer.create_subscription(PointCloud2, "/lane_height_check/output/pointcloud",
                                 got.append, 10)
        pub_c = peer.create_publisher(PointCloud2, "/lane_height_check/input/pointcloud", 10)
        pub_o = peer.create_publisher(Odometry, "/lane_height_check/input/kinematic_state", 10)
        cloud = np.r_[road(2, 30, -3, 3), box(15.0, 1.0, 0.3, 0.15)].astype(np.float32)
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(peer)
        for k in range(30):
            stamp = peer.get_clock().now().to_msg()
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp, "map"
            o.pose.pose.orientation.w = 1.0
            pub_o.publish(o)
            pub_c.publish(L.to_cloud(cloud, stamp, "base_link"))
            for _ in range(5):
                ex.spin_once(timeout_sec=0.02)
        sizes = [m.width * m.height for m in got]
        assert sizes and max(sizes) > 0, sizes
        assert got[-1].header.frame_id == "base_link"
        out = L.from_cloud(got[-1])
        assert np.all(np.abs(out[:, 0] - 15.0) < 0.3)
    finally:
        ros_down(locals())   # before rclpy.shutdown (scensim issue 246)
        rclpy.shutdown()


def test_the_node_reports_a_status_for_a_cloud_before_its_first_pose(tmp_path):
    """Scensim issue 180's P8: a status for every raw cloud. Before the EKF's first pose the
    node can check nothing, and it says so rather than staying silent."""
    rclpy = pytest.importorskip("rclpy")
    import json
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    straight_map(tmp_path)
    vi = tmp_path / "vehicle_info.param.yaml"
    vi.write_text("/**:\n  ros__parameters:\n" + "".join(
        f"    {k}: {v}\n" for k, v in VEHICLE.items()))
    body = tmp_path / "body.param.yaml"
    body.write_text("/**:\n  ros__parameters:\n    ground_clearance: 0.138\n")
    rclpy.init(args=["--ros-args", "-p", f"map_path:={tmp_path}",
                     "--params-file", str(vi), "--params-file", str(body)])
    try:
        node = L.Node()
        peer = rclpy.create_node("lane_height_check_test_nopose")
        got = []
        peer.create_subscription(String, "/lane_height_check/debug/status",
                                 lambda m: got.append(json.loads(m.data)), 10)
        pub_c = peer.create_publisher(PointCloud2, "/lane_height_check/input/pointcloud", 10)
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(peer)
        cloud = road(2, 30, -3, 3).astype(np.float32)
        for k in range(10):
            pub_c.publish(L.to_cloud(cloud, peer.get_clock().now().to_msg(), "base_link"))
            for _ in range(5):
                ex.spin_once(timeout_sec=0.02)
        assert got, "no status before the first pose"
        assert all(s["pose"] is False and s["points"] == len(cloud) for s in got), got[:3]
    finally:
        ros_down(locals())   # before rclpy.shutdown (scensim issue 246)
        rclpy.shutdown()


def test_the_launch_wires_only_the_motion_velocity_planner():
    text = (PROFILE / "launch/autoware.launch.xml").read_text()
    assert '<arg name="lane_height_check" default="false"' in text
    assert ('<set_remap from="motion_velocity_planner:~/input/no_ground_pointcloud" '
            'to="$(var lane_height_check_topic)" if="$(var lane_height_check)"/>') in text
    assert ('<let name="lane_height_check_topic" '
            'value="/perception/obstacle_segmentation/lane_height_check/pointcloud"/>') in text
    assert '<remap from="~/output/pointcloud" to="$(var lane_height_check_topic)"/>' in text
    assert 'exec="lane_height_check"' in text


def test_obstacle_stop_copy_differs_from_upstream_only_in_the_pointcloud_check_and_min_on():
    """The copy: check_inside.pointcloud true (I2), and stop_planning.min_on_duration 0.1 s, not
    0.3 (scensim issue 180, remedy b2, the user's choice; inert under max_negative_velocity
    -100, as the copy's header says)."""
    import yaml
    up = Path("/opt/autoware/1.5.0/share/autoware_launch/config/planning/scenario_planning/"
              "lane_driving/motion_planning/motion_velocity_planner/obstacle_stop.param.yaml")
    if not up.exists():
        pytest.skip("no upstream autoware_launch 1.5.0")
    ours = yaml.safe_load((PROFILE / "config/planning/motion_velocity_planner/"
                           "obstacle_stop.lane_height_check.param.yaml").read_text())
    theirs = yaml.safe_load(up.read_text())
    o = ours["/**"]["ros__parameters"]["obstacle_stop"]
    f = o["obstacle_filtering"]
    assert f["check_inside"]["pointcloud"] is True
    f["check_inside"]["pointcloud"] = False
    assert o["stop_planning"]["min_on_duration"] == 0.1
    assert theirs["/**"]["ros__parameters"]["obstacle_stop"]["stop_planning"]["min_on_duration"] == 0.3
    o["stop_planning"]["min_on_duration"] = 0.3
    # a3 (scensim issue 180): a point-cloud stop candidate counts from its 2nd associated cloud,
    # not its 6th; the velocity it waits for is unused (use_estimated_velocity false)
    v = o["pointcloud_segmentation"]["velocity_estimation"]
    assert v["use_estimated_velocity"] is False
    assert v["required_velocity_count"] == 1
    assert theirs["/**"]["ros__parameters"]["obstacle_stop"]["pointcloud_segmentation"][
        "velocity_estimation"]["required_velocity_count"] == 5
    v["required_velocity_count"] = 5
    assert ours == theirs


def test_the_launch_gives_obstacle_stop_the_copy_only_with_lane_height_check():
    """With lane_height_check:=true the motion velocity planner's obstacle_stop reads the copy
    (min_on_duration 0.1, remedy b2); without it, obstacle_stop_param_path (upstream's)."""
    import xml.etree.ElementTree as ET
    root = ET.parse(PROFILE / "launch" / "autoware.launch.xml").getroot()
    lets = [e for e in root.iter("let") if e.get("name") == "obstacle_stop_param_path"]
    assert len(lets) == 1 and lets[0].get("if") == "$(var lane_height_check)"
    assert lets[0].get("value").endswith(
        "/config/planning/motion_velocity_planner/obstacle_stop.lane_height_check.param.yaml")
    arg = [e for e in root.iter("arg") if e.get("name") == "obstacle_stop_param_path"]
    assert arg and "obstacle_stop.param.yaml" in arg[0].get("default")
    handed = [a for inc in root.iter("include") for a in inc.iter("arg")
              if a.get("name") == "obstacle_stop_param_path"]
    assert [a.get("value") for a in handed] == ["$(var obstacle_stop_param_path)"]
    text = (PROFILE / "launch" / "components" / "tier4_planning_component.launch.xml").read_text()
    assert ('<arg name="motion_velocity_planner_obstacle_stop_module_param_path" '
            'value="$(var obstacle_stop_param_path)"/>') in text


def test_the_argument_check_refuses_what_lane_height_check_cannot_do():
    loader = importlib.machinery.SourceFileLoader(
        "check_launch_args", str(PROFILE / "scripts" / "check_launch_args"))
    spec = importlib.util.spec_from_loader("check_launch_args", loader)
    m = importlib.util.module_from_spec(spec)
    loader.exec_module(m)
    assert m.problems(["lane_height_check:=true"]) == []
    assert m.problems(["lane_height_check:=false", "autoware_release:=2.0.0"]) == []
    assert "is not one of true, false" in m.problems(["lane_height_check:=yes"])[0]
    p = m.problems(["lane_height_check:=true", "autoware_release:=2.1.0"])
    assert len(p) == 1 and "Autoware 1.5.0" in p[0]
    p = m.problems(["lane_height_check:=true", "obstacle_stop_param_path:=/x.yaml"])
    assert len(p) == 1 and "obstacle_stop_param_path" in p[0]


# --- numpy only (scensim issue 180: apt's matplotlib and scipy break under a user-site numpy 2) --

def test_the_node_imports_neither_matplotlib_nor_scipy(tmp_path):
    """On a host whose ~/.local numpy 2.x shadows the system's 1.21, apt's matplotlib and scipy
    fail to import (243's gate on dc3f67f4); the node runs on numpy alone."""
    import subprocess
    import sys
    straight_map(tmp_path)
    code = (
        "import importlib.machinery, importlib.util, sys\n"
        f"loader = importlib.machinery.SourceFileLoader('lhc', {str(PROFILE / 'scripts' / 'lane_height_check')!r})\n"
        "m = importlib.util.module_from_spec(importlib.util.spec_from_loader('lhc', loader))\n"
        "loader.exec_module(m)\n"
        "s = m.Settings.from_vehicle({'wheel_base': 3.0, 'front_overhang': 0.8, 'rear_overhang': 1.0,"
        " 'wheel_tread': 1.6, 'left_overhang': 0.25, 'right_overhang': 0.25}, 0.138)\n"
        f"c = m.LaneHeightCheck({str(tmp_path)!r}, s)\n"
        "import numpy as np\n"
        "p = c.obstacle_points(np.array([[15.0, 1.0, 0.2]] * 5), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))\n"
        "m.detections(p); m.Persistence().update(m.detections(p))\n"
        "bad = sorted(k for k in sys.modules if k.split('.')[0] in ('matplotlib', 'scipy'))\n"
        "print(','.join(bad))\n")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == "", out.stdout


def test_point_in_polygon_counts_edges_and_vertices_as_inside():
    """Adjacent lanelets share an edge: a point on it is on the carriageway either way."""
    sq = np.array([[0.0, 0.0], [4.0, 0.0], [4.0, 2.0], [0.0, 2.0]])
    pts = np.array([[2.0, 1.0], [5.0, 1.0], [-0.1, 1.0], [2.0, 2.1],
                    [0.0, 1.0], [4.0, 1.0], [2.0, 0.0], [2.0, 2.0],      # on the edges
                    [0.0, 0.0], [4.0, 2.0]])                             # on vertices
    assert L.inside_polygon(sq, pts).tolist() == [True, False, False, False,
                                                  True, True, True, True, True, True]


def test_point_in_polygon_on_a_concave_and_a_winding_polygon():
    # an L (concave), and the same listed clockwise: the even-odd rule is orientation-free
    ell = np.array([[0.0, 0.0], [3.0, 0.0], [3.0, 1.0], [1.0, 1.0], [1.0, 3.0], [0.0, 3.0]])
    pts = np.array([[0.5, 2.5], [2.0, 0.5], [2.0, 2.0], [0.5, 0.5], [1.0 + 1e-6, 2.0]])
    want = [True, True, False, True, False]
    assert L.inside_polygon(ell, pts).tolist() == want
    assert L.inside_polygon(ell[::-1], pts).tolist() == want
    # a ray through a vertex (y = 1, the L's reflex corner) is counted once
    assert L.inside_polygon(ell, np.array([[0.5, 1.0], [2.0, 1.0], [-1.0, 1.0]])).tolist() == \
        [True, True, False]


def test_the_disc_max_filter_matches_a_brute_force_one():
    rng = np.random.default_rng(180)
    top = np.where(rng.random((40, 30)) < 0.3, rng.normal(size=(40, 30)), -np.inf)
    got = L.disc_max(top, 3)
    want = np.full_like(top, -np.inf)
    for i in range(top.shape[0]):
        for j in range(top.shape[1]):
            for di in range(-3, 4):
                for dj in range(-3, 4):
                    if di * di + dj * dj <= 9 and 0 <= i + di < 40 and 0 <= j + dj < 30:
                        want[i, j] = max(want[i, j], top[i + di, j + dj])
    assert np.array_equal(got, want)


def test_connected_cells_are_labelled_with_8_connectivity():
    g = np.zeros((6, 6), bool)
    g[0, 0] = g[1, 1] = True               # diagonal: one group
    g[3, 3] = g[3, 4] = g[4, 4] = True     # an L: one group
    g[0, 5] = True                         # alone
    lab, n = L.label8(g)
    assert n == 3
    assert lab[0, 0] == lab[1, 1] != 0
    assert lab[3, 3] == lab[3, 4] == lab[4, 4] != lab[0, 0]
    assert lab[0, 5] not in (0, lab[0, 0], lab[3, 3])
    assert (lab[~g] == 0).all()


def test_the_lanes_raster_agrees_with_the_exact_polygon_away_from_its_edges():
    """Lanes rasterises each lanelet once (CELL_LANE cells), so a frame is a table lookup: it
    must agree with the exact test except within a cell of an edge, where it counts inside."""
    a = np.radians(np.arange(0, 181, 3))
    left = np.c_[30 * np.cos(a), 30 * np.sin(a)]
    right = np.c_[26.5 * np.cos(a), 26.5 * np.sin(a)]
    poly = np.r_[left, right[::-1]]
    lanes = L.Lanes([poly])
    rng = np.random.default_rng(180)
    pts = rng.uniform([-32, -2], [32, 32], size=(40000, 2))
    exact = L.inside_polygon(poly, pts)
    got = lanes.contains(pts)
    r = np.hypot(pts[:, 0], pts[:, 1])
    near_edge = (np.abs(r - 26.5) < 1.5 * L.CELL_LANE) | (np.abs(r - 30.0) < 1.5 * L.CELL_LANE) \
        | (np.abs(pts[:, 1]) < 1.5 * L.CELL_LANE)
    assert (got[~near_edge] == exact[~near_edge]).all()
    assert (got | ~exact).all()                     # everything inside stays inside
    on = np.c_[28.25 * np.cos(a[1:-1]), 28.25 * np.sin(a[1:-1])]
    assert lanes.contains(on).all()
    assert lanes.contains(left[5:10]).all() and lanes.contains(right[5:10]).all()


# --- the reach along the route (scensim issue 180, 2026-11-28: R1 to R7) ---------------------

def arc_path(points, step=0.5):
    """A polyline through `points` [(x, y, z)], resampled every `step` m: a planned trajectory."""
    pts = np.asarray(points, float)
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b[:2] - a[:2]) / step)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return np.array(out)


def hairpin(radius=10.0, straight=10.0):
    """The centreline of a hairpin: +x to x = straight, a half circle of `radius` about
    (straight, radius), then -x back to x = 0."""
    a = np.linspace(-np.pi / 2, np.pi / 2, 64)
    turn = np.c_[straight + radius * np.cos(a), radius + radius * np.sin(a), 0.0 * a]
    return np.r_[[[-5.0, 0.0, 0.0]], turn, [[0.0, 2 * radius, 0.0]]]


def hairpin_map(tmp_path, radius=10.0):
    centre = arc_path(hairpin(radius), 1.0)
    d = np.gradient(centre[:, :2], axis=0)
    n = np.c_[-d[:, 1], d[:, 0]] / np.linalg.norm(d, axis=1)[:, None]
    left, right = centre[:, :2] + 3.5 * n, centre[:, :2] - 3.5 * n
    write_osm(tmp_path / "lanelet2_map.osm", [("road", [tuple(p) for p in left],
                                                [tuple(p) for p in right])])
    xs, ys = np.meshgrid(np.arange(-8, 30, 0.2), np.arange(-6, 2 * radius + 6, 0.2))
    write_pcd(tmp_path / "pointcloud_map.pcd", np.c_[xs.ravel(), ys.ravel(), 0.0 * xs.ravel()])
    return tmp_path, arc_path(hairpin(radius))


def on_hairpin(arc, radius=10.0, straight=10.0, x0=2.0):
    """The point `arc` m along the hairpin's centreline from a car at (x0, 0)."""
    if arc <= straight - x0:
        return x0 + arc, 0.0
    t = (arc - (straight - x0)) / radius - np.pi / 2
    return straight + radius * np.cos(t), radius + radius * np.sin(t)


def test_r1_a_rock_on_a_hairpin_beyond_base_links_reach_counts_along_the_route(tmp_path):
    d, path = hairpin_map(tmp_path)
    x, y = on_hairpin(26.0)                      # 26 m of arc ahead, about 12 m to the side
    assert y > 6.0
    c = checker(d)
    car = pose(x=2.0)
    cloud = box(x - 2.0, y, 0.3, 0.15)          # base_link at (2, 0), level: map less (2, 0)
    assert len(c.obstacle_points(cloud, car)) == 0                       # base_link's reach
    assert c.last_reach == "base_link"
    pts = c.obstacle_points(cloud, car, trajectory=path, trajectory_age=0.1)
    assert len(pts) > 0 and np.all(np.hypot(pts[:, 0] - x, pts[:, 1] - y) < 0.4)
    assert c.last_reach == "route"


def test_r2_another_leg_aside_the_route_is_ignored(tmp_path):
    d = flat_legs_map(tmp_path)
    path = arc_path([(-5.0, 0.0, 0.0), (60.0, 0.0, 0.0)])
    c = checker(d)
    assert len(c.obstacle_points(box(15.0, 12.0, 0.3, 0.30), POSE0, trajectory=path)) == 0


def test_r3_a_rock_in_the_next_lane_counts_along_the_route(tmp_path):
    d = flat_legs_map(tmp_path)
    path = arc_path([(-5.0, 0.0, 0.0), (60.0, 0.0, 0.0)])
    c = checker(d)
    for y in (3.5, -3.5):
        assert len(c.obstacle_points(box(15.0, y, 0.3, 0.15), POSE0, trajectory=path)) > 0, y


def test_r4_the_band_follows_the_trajectorys_height_on_a_steep_grade(tmp_path):
    z = lambda x, y: 0.15 * x                      # 15 %: the road 28 m on is 4.2 m up
    c = checker(straight_map(tmp_path, z))
    car = dict(x=0.0, y=1.0, z=0.0, pitch=-math.atan(0.15))
    # 0.30 m: on a 15 % grade the reference (the highest map point within 0.5 m) stands 0.075 m
    # over the rock's foot, so a 0.15 m rock is under h there; the band, not h, is tested here
    rock = box(28.0, 1.0, 0.3, 0.30, z0=float(z(28.0, 1.0)))
    cloud = seen_from(rock, **car)
    assert len(c.obstacle_points(cloud, pose(**car))) == 0            # the car's band: out
    path = arc_path([(-5.0, 1.0, -0.75), (60.0, 1.0, 9.0)])
    assert len(c.obstacle_points(cloud, pose(**car), trajectory=path)) > 0


@pytest.mark.parametrize("why", ["none", "stale", "off"])
def test_r5_without_a_usable_trajectory_the_reach_is_base_links(tmp_path, why):
    d, path = hairpin_map(tmp_path)
    x, y = on_hairpin(26.0)
    c = checker(d)
    car = pose(x=2.0, y=3.0 if why == "off" else 0.0)
    cloud = box(x - 2.0, y - (3.0 if why == "off" else 0.0), 0.3, 0.15)
    kw = {"none": {}, "stale": {"trajectory": path, "trajectory_age": 1.5},
          "off": {"trajectory": path, "trajectory_age": 0.1}}[why]
    assert len(c.obstacle_points(cloud, car, **kw)) == 0
    assert c.last_reach == "base_link"


def test_r6_nothing_behind_base_link_or_beyond_30_m_of_arc_is_in_reach(tmp_path):
    d, path = hairpin_map(tmp_path)
    c = checker(d)
    car = pose(x=2.0)
    behind = box(-3.0 - 2.0, 0.0, 0.3, 0.30)      # on the trajectory, 5 m behind base_link
    assert len(c.obstacle_points(behind, car, trajectory=path)) == 0
    x, y = on_hairpin(34.0)                      # 34 m of arc ahead
    assert len(c.obstacle_points(box(x - 2.0, y, 0.3, 0.30), car, trajectory=path)) == 0


def test_r7_a_rock_the_path_swerves_around_still_counts(tmp_path):
    """Behaviour path avoidance shifts the trajectory around a rock. A rock 2 m off a path
    shifted 2.5 m is 2 m from its nearest point and counts. A shift beyond the reach (the rock
    more than 6 m off the shifted path) leaves it out: the car then passes more than 6 m from
    it, wider than its own width and the next lane, so nothing it does there meets the rock."""
    d = flat_legs_map(tmp_path)
    c = checker(d)

    def shifted(s):
        return arc_path([(-5.0, 0.0, 0.0), (10.0, 0.0, 0.0), (15.0, s, 0.0), (21.0, s, 0.0),
                         (26.0, 0.0, 0.0), (60.0, 0.0, 0.0)])
    rock = box(18.0, 0.5, 0.3, 0.15)             # 2 m off the 2.5 m shift
    assert len(c.obstacle_points(rock, POSE0, trajectory=shifted(2.5))) > 0
    far = box(18.0, -0.5, 0.3, 0.15)             # 6.5 m off a 6 m shift
    assert len(c.obstacle_points(far, POSE0, trajectory=shifted(6.0))) == 0


# --- the detection's minimum points (scensim issue 180, remedy e1) ---------------------------

def test_step_takes_the_minimum_points_of_a_detection():
    """step's min_points reaches detections: two returns on a low rock are a detection at 2 and
    not at 3 (MIN_POINTS, the default)."""
    class Fixed:
        last_reach = "base_link"

        def obstacle_points(self, cloud, pose, trajectory=None, trajectory_age=0.0):
            return np.array([[10.0, 0.0, 0.2], [10.1, 0.05, 0.2]])
    assert L.MIN_POINTS == 3
    pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    s = L.Settings(0.098, 3.717, 0.977, 1.044)
    _, dets3, _ = L.step(Fixed(), L.Persistence(), L.MaskHold(s), np.zeros((0, 3)), pose)
    _, dets2, _ = L.step(Fixed(), L.Persistence(), L.MaskHold(s), np.zeros((0, 3)), pose,
                         min_points=2)
    assert dets3 == [] and len(dets2) == 1


def test_min_points_of_takes_an_integer_of_at_least_one():
    assert L.min_points_of(None) == L.MIN_POINTS
    assert L.min_points_of(2) == 2 and L.min_points_of("2") == 2
    for bad in (0, -1, "two", 2.5):
        with pytest.raises(SystemExit):
            L.min_points_of(bad)


def test_the_launch_passes_min_points_2_to_the_node():
    """remedy e1: the profile runs the check with min_points 2, an argument
    (lane_height_check_min_points, default 2) the node reads as its parameter min_points."""
    import xml.etree.ElementTree as ET
    root = ET.parse(PROFILE / "launch" / "autoware.launch.xml").getroot()
    arg = [e for e in root.iter("arg") if e.get("name") == "lane_height_check_min_points"]
    assert len(arg) == 1 and arg[0].get("default") == "2"
    node = [e for e in root.iter("node") if e.get("exec") == "lane_height_check"]
    assert len(node) == 1
    params = {p.get("name"): p.get("value") for p in node[0].iter("param") if p.get("name")}
    assert params["min_points"] == "$(var lane_height_check_min_points)"
    src = (PROFILE / "scripts" / "lane_height_check").read_text()
    assert 'min_points_of(get("min_points")' in src and "min_points=self.min_points" in src


def test_the_argument_check_refuses_a_bad_min_points():
    loader = importlib.machinery.SourceFileLoader(
        "check_launch_args", str(PROFILE / "scripts" / "check_launch_args"))
    spec = importlib.util.spec_from_loader("check_launch_args", loader)
    m = importlib.util.module_from_spec(spec)
    loader.exec_module(m)
    assert m.problems(["lane_height_check:=true", "lane_height_check_min_points:=2"]) == []
    p = m.problems(["lane_height_check:=true", "lane_height_check_min_points:=0"])
    assert len(p) == 1 and "lane_height_check_min_points" in p[0]
    p = m.problems(["lane_height_check:=true", "lane_height_check_min_points:=two"])
    assert len(p) == 1 and "lane_height_check_min_points" in p[0]


# --- the pose at the cloud's stamp (scensim issue 208) ---------------------------------------
#
# The EKF's newest kinematic_state is stamped about 0.15 s after the cloud it is paired with,
# so a cloud mapped by it lands v x 0.15 s ahead (0.63 m at 4.17 m/s): the lane mask and the
# height reference are looked up there. The node keeps the recent poses and maps a cloud by
# the pose at the cloud's own stamp.

def test_the_pose_buffer_interpolates_between_its_poses():
    b = L.PoseBuffer()
    b.add(10.0, pose(0.0, 0.0, 0.0, yaw=0.0))
    b.add(10.2, pose(2.0, 1.0, 0.4, yaw=0.4))
    p, age = b.at(10.05)
    assert age == pytest.approx(0.0)
    assert p[:3] == pytest.approx((0.5, 0.25, 0.1))
    assert p[3:] == pytest.approx(quat(yaw=0.1))


def test_the_pose_buffer_takes_the_shorter_way_round():
    """q and -q are one rotation: the interpolation must not swing the long way."""
    b = L.PoseBuffer()
    q0, q1 = quat(yaw=3.0), quat(yaw=-3.0)
    b.add(0.0, (0.0, 0.0, 0.0) + q0)
    b.add(1.0, (0.0, 0.0, 0.0) + tuple(-c for c in q1))
    p, _ = b.at(0.5)
    yaw = math.atan2(2 * (p[6] * p[5] + p[3] * p[4]), 1 - 2 * (p[4] ** 2 + p[5] ** 2))
    assert abs(abs(yaw) - math.pi) < 1e-6


def test_the_pose_buffer_never_extrapolates_past_its_newest_pose():
    b = L.PoseBuffer()
    b.add(10.0, pose(0.0))
    b.add(10.1, pose(1.0))
    p, age = b.at(10.3)
    assert p[:3] == pytest.approx((1.0, 0.0, 0.0))
    assert age == pytest.approx(0.2)        # the cloud is 0.2 s newer than the pose used


def test_the_pose_buffer_takes_its_oldest_pose_for_an_older_stamp():
    b = L.PoseBuffer()
    b.add(10.0, pose(0.0))
    b.add(10.1, pose(1.0))
    p, age = b.at(9.9)
    assert p[:3] == pytest.approx((0.0, 0.0, 0.0))
    assert age == pytest.approx(-0.1)       # the cloud is 0.1 s older than the pose used


def test_the_pose_buffer_keeps_its_span_and_sorts_late_poses():
    b = L.PoseBuffer(span=1.0)
    for k in range(30):
        b.add(10.0 + 0.1 * k, pose(float(k)))
    b.add(12.85, pose(28.5))                # arrives after 12.9's
    assert b.oldest() >= 12.9 - 1.0 - 1e-9
    p, age = b.at(12.85)
    assert p[0] == pytest.approx(28.5) and age == pytest.approx(0.0)
    p, _ = b.at(12.875)
    assert p[0] == pytest.approx(28.75)


def test_an_empty_pose_buffer_has_no_pose():
    assert L.PoseBuffer().at(1.0) is None


def test_the_node_maps_a_cloud_by_the_pose_at_its_stamp(tmp_path):
    """Two poses 0.15 s apart, the newer 20 m off the road, and a cloud stamped at the older:
    mapped by the newer the rock lies off the lanelets and is never published; mapped by the
    pose at its stamp it is on the road, published, and the status's pose_age is 0."""
    rclpy = pytest.importorskip("rclpy")
    import json
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    straight_map(tmp_path)
    vi = tmp_path / "vehicle_info.param.yaml"
    vi.write_text("/**:\n  ros__parameters:\n" + "".join(
        f"    {k}: {v}\n" for k, v in VEHICLE.items()))
    body = tmp_path / "body.param.yaml"
    body.write_text("/**:\n  ros__parameters:\n    ground_clearance: 0.138\n")
    rclpy.init(args=["--ros-args", "-p", f"map_path:={tmp_path}",
                     "--params-file", str(vi), "--params-file", str(body)])
    try:
        node = L.Node()
        peer = rclpy.create_node("lane_height_check_test_stamp")
        got, status = [], []
        peer.create_subscription(PointCloud2, "/lane_height_check/output/pointcloud",
                                 got.append, 10)
        peer.create_subscription(String, "/lane_height_check/debug/status",
                                 lambda m: status.append(json.loads(m.data)), 10)
        pub_c = peer.create_publisher(PointCloud2, "/lane_height_check/input/pointcloud", 10)
        pub_o = peer.create_publisher(Odometry, "/lane_height_check/input/kinematic_state", 10)
        cloud = np.r_[road(2, 30, -3, 3), box(15.0, 1.0, 0.3, 0.15)].astype(np.float32)
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(peer)

        def stamp(t):
            return Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))

        for k in range(30):
            t = 1000.0 + 0.1 * k
            for dt, y in ((0.0, 0.0), (0.15, 20.0)):
                o = Odometry()
                o.header.stamp, o.header.frame_id = stamp(t + dt), "map"
                o.pose.pose.position.y = y
                o.pose.pose.orientation.w = 1.0
                pub_o.publish(o)
                for _ in range(3):
                    ex.spin_once(timeout_sec=0.01)
            pub_c.publish(L.to_cloud(cloud, stamp(t), "base_link"))
            for _ in range(5):
                ex.spin_once(timeout_sec=0.02)
        sizes = [m.width * m.height for m in got]
        assert sizes and max(sizes) > 0, sizes
        out = L.from_cloud(got[-1])
        assert np.all(np.abs(out[:, 0] - 15.0) < 0.3)
        ages = [s["pose_age"] for s in status if s.get("pose")]
        assert ages and all(abs(a) < 1e-6 for a in ages), ages[:5]
    finally:
        ros_down(locals())   # before rclpy.shutdown (scensim issue 246)
        rclpy.shutdown()


# --- the check's own latency (scensim issue 180, the live lap at 80000e03) -------------------
#
# Live, the route reach measured each of a frame's 74k points against every route segment: 70 ms
# a frame (p50) against a 50 ms input, so each cloud was about 0.3 s old when taken, 40 % were
# dropped, and the pose callbacks starved behind them (pose_age 0.1 s). The kept points must
# not change; only the cost.

def frame_like_live(seed=0, n=74000):
    """A frame shaped like the live one: about 74k points out to 40 m around a car at x 20 on
    straight_map's road, with a 15 cm rock 12 m ahead in the left wheel track, in base_link."""
    rng = np.random.default_rng(seed)
    r = 40.0 * np.sqrt(rng.random(n))
    a = rng.random(n) * 2 * np.pi
    pts = np.c_[r * np.cos(a), r * np.sin(a), rng.normal(0.0, 0.02, n)]
    tall = rng.random(n) < 0.2                        # walls, poles, trees: up to 6 m
    pts[tall, 2] = rng.random(tall.sum()) * 6.0
    return np.r_[pts, box(12.0, 0.8, 0.3, 0.15)]


def the_old_order(c, cloud, car, trajectory, age):
    """obstacle_points as it stood at asv 3cf27b3 on the route branch: every point mapped and
    measured for reach, then the lane and height tests."""
    s, p = c.s, np.asarray(cloud, float)
    ego = ((p[:, 0] > -s.rear - L.EGO_MARGIN) & (p[:, 0] < s.front + L.EGO_MARGIN)
           & (np.abs(p[:, 1]) < s.half_width + L.EGO_MARGIN))
    route = L.usable_route(trajectory, age, car)
    assert route is not None
    m = L.to_map(p[~ego], car)
    m = m[route.in_reach(m, s.reach, s.band)]
    m = m[c.lanes.contains(m[:, :2])]
    return m[m[:, 2] - c.ref.at(m[:, :2]) > s.h]


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_l1_the_route_reach_keeps_exactly_the_points_it_kept(tmp_path, seed):
    c = checker(straight_map(tmp_path))
    car = pose(20.0, 1.0)
    path = arc_path([(-5.0, 1.0, 0.0), (35.0, 1.0, 0.0), (60.0, 4.0, 0.0), (100.0, 4.0, 0.0)],
                    0.5)
    cloud = frame_like_live(seed)
    want = the_old_order(c, cloud, car, path, 0.1)
    got = c.obstacle_points(cloud, car, trajectory=path, trajectory_age=0.1)
    assert c.last_reach == "route"
    assert len(want) > 0
    assert np.array_equal(got, want)


def test_l2_on_a_hairpin_the_route_reach_keeps_exactly_the_points_it_kept(tmp_path):
    d, path = hairpin_map(tmp_path)
    c = checker(d)
    car = pose(x=2.0)
    rocks = [box(*on_hairpin(arc), 0.3, 0.15) - [2.0, 0.0, 0.0] for arc in (8.0, 18.0, 26.0)]
    cloud = np.concatenate([frame_like_live(3, 30000)] + rocks)
    want = the_old_order(c, cloud, car, path, 0.1)
    got = c.obstacle_points(cloud, car, trajectory=path, trajectory_age=0.1)
    assert len(want) > 0
    assert np.array_equal(got, want)


def test_l3_is_a_perf_test():
    """Scensim issue 237: how fast code runs is not asserted in seconds in `just test`; with no
    slower path in the process to compare with, the 20 ms check is a perf test, which `just test`
    leaves out and `just perf` runs on an idle host."""
    marks = {m.name for m in getattr(test_l3_a_live_sized_frame_on_the_route_takes_under_20_ms,
                                     "pytestmark", [])}
    assert "perf" in marks and "skipif" not in marks


@pytest.mark.perf
def test_l3_a_live_sized_frame_on_the_route_takes_under_20_ms(tmp_path):
    c = checker(straight_map(tmp_path))
    car = pose(20.0, 1.0)
    path = arc_path([(-5.0, 1.0, 0.0), (100.0, 1.0, 0.0)], 0.5)
    cloud = frame_like_live()
    times = []
    for _ in range(7):
        t0 = time.perf_counter()
        c.obstacle_points(cloud, car, trajectory=path, trajectory_age=0.1)
        times.append(time.perf_counter() - t0)
    assert c.last_reach == "route"
    assert np.median(times) < 0.020, f"{np.median(times) * 1e3:.1f} ms"


# --- the node keeps up: the newest cloud, and poses beside it ---------------------------------

def node_params(tmp_path):
    straight_map(tmp_path)
    vi = tmp_path / "vehicle_info.param.yaml"
    vi.write_text("/**:\n  ros__parameters:\n" + "".join(
        f"    {k}: {v}\n" for k, v in VEHICLE.items()))
    body = tmp_path / "body.param.yaml"
    body.write_text("/**:\n  ros__parameters:\n    ground_clearance: 0.138\n")
    return ["--ros-args", "-p", f"map_path:={tmp_path}",
            "--params-file", str(vi), "--params-file", str(body)]


def test_n1_the_node_takes_only_the_newest_cloud_and_reads_poses_in_their_own_group(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    rclpy.init(args=node_params(tmp_path))
    try:
        node = L.Node()
        subs = {s.topic_name.rsplit("/", 1)[-1]: s for s in node.subscriptions}
        cloud, kin, traj = subs["pointcloud"], subs["kinematic_state"], subs["trajectory"]
        assert cloud.qos_profile.depth == 1
        assert kin.callback_group is not cloud.callback_group
        assert traj.callback_group is not cloud.callback_group
        assert isinstance(L.executor(), rclpy.executors.MultiThreadedExecutor)
    finally:
        ros_down(locals())   # before rclpy.shutdown (scensim issue 246)
        rclpy.shutdown()


def in_child(fn, *args, timeout=300.0):
    """fn(*args) in a child process, its value returned (scensim issue 246). A crash there
    fails the test with every thread's trace (faulthandler) instead of killing pytest and the
    gate; an exception fails it with the exception; a child still running after `timeout` s
    dumps its threads and is killed. The child is spawned, not forked: a fork of a process
    whose earlier tests ran rclpy (DDS threads holding locks) hung; so `fn` is a module-level
    function and its arguments are picklable."""
    import multiprocessing
    import os
    import signal
    import tempfile
    ctx = multiprocessing.get_context("spawn")
    recv, send = ctx.Pipe(duplex=False)
    with tempfile.NamedTemporaryFile("w+", suffix=".trace", delete=False) as f:
        trace = f.name
    child = ctx.Process(target=_child_main, args=(send, trace, fn, args), daemon=True)
    child.start()
    send.close()
    try:
        got = None
        if recv.poll(timeout):
            try:
                got = recv.recv()
            except EOFError:   # the child died before it could answer
                pass
        child.join(10.0)
        if got is not None and got[0] == "value":
            return got[1]
        if got is not None:
            raise AssertionError(f"in the child process:\n{got[1]}")
        if child.is_alive():
            os.kill(child.pid, signal.SIGABRT)   # faulthandler dumps every thread first
            child.join(5.0)
            if child.is_alive():
                child.kill()
            child.join(5.0)
            with open(trace) as f:
                dump = f.read()
            raise AssertionError(f"the child process still ran after {timeout:.0f} s:\n{dump}")
        code = child.exitcode
        with open(trace) as f:
            dump = f.read()
        what = f"signal {-code}" if code is not None and code < 0 else f"exit {code}"
        raise AssertionError(f"the child process died ({what}):\n{dump}")
    finally:
        os.unlink(trace)


def _child_main(send, trace, fn, args):
    """in_child's child: faulthandler to `trace`, fn's value or error back through `send`."""
    import faulthandler
    import os
    import traceback
    out = open(trace, "w")
    faulthandler.enable(out, all_threads=True)
    try:
        send.send(("value", fn(*args)))
    except BaseException:   # everything goes back, pytest's Skipped too
        send.send(("error", traceback.format_exc()))
    finally:
        send.close()
        out.flush()
        os._exit(0)


def keepup_run(tmp_path, stretch=1.0, backlog=False, frame=0.070, single_threaded=False):
    """_keepup_run in a child process (in_child; scensim issue 246)."""
    pytest.importorskip("rclpy")
    return in_child(_keepup_run, tmp_path, stretch, backlog, frame, single_threaded)


def _keepup_run(tmp_path, stretch=1.0, backlog=False, frame=0.070, single_threaded=False):
    """Clouds and poses published every 0.05 s for 3 s, each node frame slowed to 70 ms as live;
    `stretch` multiplies both (and the run's length), as a loaded host stretches every timing in
    the process alike. Returns each output's age on the clock (s), each output's frames
    behind (the clouds the test published after that output's cloud and before receiving it),
    the status lines' pose ages, and the publish loop's period as it ran (median, s).
    `backlog`: the node's cloud subscription is made depth 10,
    reliable (a queue that backs up), the regression n2 guards against (scensim issue 228);
    `frame`: the node frame's length before the stretch; `single_threaded`: the node's executor
    single-threaded (test_n2f's regression). It runs in its own process (keepup_run), so it
    patches the module directly."""
    rclpy = pytest.importorskip("rclpy")
    import json
    import threading
    import rclpy.node  # noqa: F811  loads the submodule the monkeypatch below reads (rclpy.node.Node)
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    real_step = L.step

    period = 0.05 * stretch

    def slow_step(*a, **k):
        time.sleep(frame * stretch)
        return real_step(*a, **k)

    L.step = slow_step
    if backlog:
        real_sub = rclpy.node.Node.create_subscription

        def deep(self, kind, topic, cb, qos, **k):
            if topic == "~/input/pointcloud":
                qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            return real_sub(self, kind, topic, cb, qos, **k)

        rclpy.node.Node.create_subscription = deep
    rclpy.init(args=node_params(tmp_path))
    try:
        node = L.Node()
        peer = rclpy.create_node("lane_height_check_test_keepup")
        got, status, sent = [], [], []
        clock = peer.get_clock()
        peer.create_subscription(
            PointCloud2, "/lane_height_check/output/pointcloud",
            lambda m: got.append((rclpy.time.Time.from_msg(m.header.stamp).nanoseconds,
                                  clock.now().nanoseconds)), 10)
        peer.create_subscription(String, "/lane_height_check/debug/status",
                                 lambda m: status.append(json.loads(m.data)), 10)
        pub_c = peer.create_publisher(PointCloud2, "/lane_height_check/input/pointcloud", 10)
        pub_o = peer.create_publisher(Odometry, "/lane_height_check/input/kinematic_state", 10)
        ex = rclpy.executors.SingleThreadedExecutor() if single_threaded else L.executor()
        pex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(node)
        pex.add_node(peer)
        threads = [threading.Thread(target=e.spin, daemon=True) for e in (ex, pex)]
        for t in threads:
            t.start()
        cloud = np.r_[road(2, 30, -3, 3), box(15.0, 1.0, 0.3, 0.15)].astype(np.float32)
        t_end = time.monotonic() + 3.0 * stretch
        while time.monotonic() < t_end:
            stamp = clock.now().to_msg()
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp, "map"
            o.pose.pose.orientation.w = 1.0
            pub_o.publish(o)
            pub_c.publish(L.to_cloud(cloud, stamp, "base_link"))
            sent.append(rclpy.time.Time.from_msg(stamp).nanoseconds)
            time.sleep(period)
        time.sleep(0.3)
        # stopped and destroyed before rclpy.shutdown and before anything is collected
        # (scensim issue 246): the executors, their threads, then both nodes
        ex.shutdown()
        pex.shutdown()
        for t in threads:
            t.join(5.0)
        assert not any(t.is_alive() for t in threads), "an executor thread outlived shutdown"
        node.destroy_node()
        peer.destroy_node()
        lag = [(now - st) * 1e-9 for st, now in got]
        behind = [sum(1 for s in sent if st < s <= now) for st, now in got]
        ages = [s["pose_age"] for s in status if s.get("pose")]
        period_run = float(np.median(np.diff(sent))) * 1e-9
        return lag, behind, ages, period_run
    finally:
        rclpy.shutdown()


POSE_AGE_PERIODS = 2   # n2's median pose_age, in publish periods (scensim issue 237)


def assert_keeps_up(lag, behind, ages, period):
    """The node keeps up: counted in frames, not seconds (scensim issue 228). An output's cloud
    waits less than one publish period for the node (it takes the newest cloud, depth 1), and its
    frame takes 70 ms, under 1.4 periods at 20 Hz; so it arrives at most about 2 frames behind
    the newest published cloud, median 2 or fewer, with jitter seen up to 4 (about 400 outputs at
    load 7 to 133). The bounds: median 2 and max 6. A backed-up queue measured 8 to 9 at the
    median and 11 at most. Seconds are not a bound: on a loaded host the whole process slows, and
    n2's median age reached 0.154 s at load 133 with the outputs still 1 frame behind.

    The poses are not starved: the median pose_age is under POSE_AGE_PERIODS publish periods
    (`period`, as the loop ran). A cloud and its pose share a stamp but arrive on two
    subscriptions, so under load a cloud is sometimes mapped by the previous pose, one period
    older (scensim issue 237: median 0.027 s in the merge queue). Poses starved behind the
    frames measured about 7 periods at the median (test_n2f)."""
    assert len(lag) >= 10 and len(ages) >= 10, (len(lag), len(ages))
    assert np.median(behind) <= 2 and max(behind) <= 6, (
        f"outputs {np.median(behind):.0f} frames behind at the median, {max(behind)} at most "
        f"({np.median(lag):.3f} s old)")
    assert np.median(ages) < POSE_AGE_PERIODS * period, (
        f"pose_age {np.median(ages):.3f} s at the median, {POSE_AGE_PERIODS} publish periods "
        f"of {period:.3f} s or more: the poses wait behind the frames")


def test_n2x_a_crash_in_a_live_executor_run_fails_its_test_with_the_trace():
    """scensim issue 246: a live executor run (keepup_run) segfaulted pytest itself, mid-GC in
    rclpy's multi-threaded executor, and with it the whole gate. Each run is now made in a child
    process: a crash there fails that test, with every thread's trace (faulthandler) in the
    message, and the rest of the session goes on. Containment, not the root cause."""
    with pytest.raises(AssertionError) as e:
        in_child(_crash)
    assert "signal 11" in str(e.value) and "Fatal Python error" in str(e.value)
    assert in_child(_value, 1.5) == [1.5, 2]
    with pytest.raises(AssertionError, match="ValueError: no"):
        in_child(_refuse)


def _crash():
    import os
    import resource
    import signal
    # No core file: this crash is the test's own. Under `ulimit -c unlimited` every gate left a
    # 24 MB python3 core that looked like a scensim issue 246 recurrence.
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    os.kill(os.getpid(), signal.SIGSEGV)


def _value(x):
    return [x, 2]


def _refuse():
    raise ValueError("no")


def test_n2_a_slow_frame_neither_backs_up_the_clouds_nor_starves_the_poses(tmp_path,
                                                                            monkeypatch):
    """Clouds and poses at 20 Hz, each frame slowed to 70 ms as live: the node takes the newest
    cloud, so its output is at most about two frames old, and the poses keep flowing, so the
    pose it maps a cloud by is at most about one publish period older than the cloud: its own
    pose, or the previous one when the cloud is taken first (scensim issue 237)."""
    assert_keeps_up(*keepup_run(tmp_path))


def test_n2b_a_loaded_host_stretches_the_seconds_not_the_frames(tmp_path, monkeypatch):
    """n2 on a loaded host, as twice as slow everywhere: the test's publish loop every 0.1 s, each
    node frame 140 ms (scensim issue 228: at load 67 to 133 the loop's period went from 0.054 s
    to 0.078-0.098 s and n2's median age to 0.136-0.154 s). The node keeps up as well as at
    20 Hz, the same frames behind, so n2's check must pass; an age limit in seconds does not."""
    assert_keeps_up(*keepup_run(tmp_path, stretch=2.0))


def test_n2d_a_pose_one_publish_late_is_not_starvation():
    """scensim issue 237: in the merge queue (run 47752811495) n2's median pose_age was 0.027 s.
    A cloud and its pose carry one stamp but come on two subscriptions in two callback groups;
    on a loaded host the cloud is sometimes taken before its own pose is added, and is mapped by
    the previous pose, one publish period older (the buffer never extrapolates). About half the
    frames that way at a loaded loop's 0.054 s period give that median. The poses still flow:
    n2 must pass."""
    ages = [0.0] * 21 + [0.054] * 21
    assert_keeps_up([0.1] * 42, [1] * 42, ages, period=0.054)


def test_n2e_poses_starved_behind_the_frames_fail_n2s_check():
    """What n2's pose_age guards against (scensim issue 180's pose_age 0.1 s live): poses that
    wait behind the slow frames. On a single-threaded executor (test_n2f) the median age came out
    0.356 s at a 0.05 s period, about 7 periods (243, 2026-12-07); one period late is not that."""
    ages = list(np.linspace(0.20, 0.49, 42))
    with pytest.raises(AssertionError, match="pose_age"):
        assert_keeps_up([0.1] * 42, [1] * 42, ages, period=0.05)


def test_n2f_a_single_threaded_node_starves_the_poses_and_fails_n2s_check(tmp_path,
                                                                          monkeypatch):
    """The regression itself: the node's executor single-threaded, so each pose waits behind
    a 70 ms frame. n2's check must fail on its pose ages."""
    with pytest.raises(AssertionError, match="pose_age"):
        assert_keeps_up(*keepup_run(tmp_path, single_threaded=True))


def test_n2c_a_backed_up_queue_fails_n2s_check(tmp_path, monkeypatch):
    """The regression n2 guards against: a cloud queue that backs up (depth 10, reliable), so the
    node works through old clouds (measured 8 to 9 frames behind at the median, 0.53 to 0.57 s
    old; scensim issue 228). n2's check must fail on it. A queue backs up only while clouds come
    faster than the node takes them, and at load 127 the test's loop slowed past the 70 ms frame
    (no backlog formed once), so here each frame takes 150 ms, which a loaded loop (0.1 s
    measured at most) still outpaces."""
    with pytest.raises(AssertionError):
        assert_keeps_up(*keepup_run(tmp_path, backlog=True, frame=0.150))


# --- the hold survives an overshoot (scensim issue 180, R180_E1B2_A2 and B1) -----------------
#
# Live, two runs stopped with the rock under the front overhang, its centre about 0.6 m behind
# the bumper and 0.15 m ahead of the front axle. The hold dropped it behind the bumper, the
# planner's stop ended, and the car drove on into it. It is now held until it falls behind the
# front axle (the front wheels have passed it); the cost is a car that stays stopped there.

AXLE = 3.005                     # VEHICLE's front axle from base_link (the wheelbase)


def test_h8_a_rock_under_the_front_overhang_stays_held_while_the_car_stands(tmp_path):
    c = checker(straight_map(tmp_path))
    rock = rock_at(40.0, 1.0)
    over = -0.45                   # the bumper 0.6 m past the rock's centre, as on A2 and B1
    gaps = list(np.arange(10.0, 0.0, -0.25)) + list(np.arange(0.0, over, -0.15)) + [over] * 40
    out = drive(c, approach(40.0, gaps), rock)
    stand = out[-40:]
    assert all(near(o, 40.0, 1.0) for o in stand), [len(o) for o in stand][:10]
    centre = L.to_base_link(stand[-1], approach(40.0, [over])[0])[:, 0].mean()
    assert AXLE < centre < FRONT


def test_h9_a_held_rock_is_dropped_once_behind_the_front_axle(tmp_path):
    c = checker(straight_map(tmp_path))
    rock = rock_at(40.0, 1.0)
    past_axle = -(FRONT - AXLE) - 0.3          # its centre 0.15 m behind the axle
    gaps = list(np.arange(10.0, 0.0, -0.25)) + [-0.45] * 5 + [past_axle] * 5
    out = drive(c, approach(40.0, gaps), rock)
    assert near(out[-6], 40.0, 1.0)
    assert all(len(o) == 0 for o in out[-4:])


# --- scensim issue 246: the guard, and the node closing in order at exit ---------------------

def test_the_guard_finds_a_node_left_undestroyed(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    rclpy.init(args=node_params(tmp_path))
    try:
        kept = rclpy.create_node("lane_height_check_test_left_over")
        gone = rclpy.create_node("lane_height_check_test_destroyed")
        gone.destroy_node()
        assert [n.get_name() for n in nodes_left_over()] == [kept.get_name()]
        kept.destroy_node()
        assert nodes_left_over() == []
    finally:
        rclpy.shutdown()


class _FakeExecutor:
    def __init__(self, calls):
        import threading
        self.calls, self.stop = calls, threading.Event()

    def spin(self):
        self.stop.wait(30)

    def shutdown(self, timeout_sec=None):
        self.calls.append(("executor.shutdown", timeout_sec))
        self.stop.set()
        return True


class _FakeNode:
    def __init__(self, calls):
        self.calls = calls

    def destroy_node(self):
        self.calls.append(("destroy_node",))


def test_the_close_steps_are_scensim_agents_order():
    import threading
    calls = []
    ex, node = _FakeExecutor(calls), _FakeNode(calls)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()
    steps = L.close_steps(ex, spinner, node, shutdown=lambda: calls.append(("rclpy shutdown",)))
    assert [n for n, _ in steps] == ["executor.shutdown", "spin thread", "destroy_node",
                                     "rclpy shutdown"]
    assert L.close_in_order(steps)
    assert not spinner.is_alive()
    assert calls == [("executor.shutdown", L.JOIN_TIMEOUT), ("destroy_node",),
                     ("rclpy shutdown",)]
    assert [n for n, _ in L.close_steps(ex, spinner, node)] == [
        "executor.shutdown", "spin thread", "destroy_node"]
    # scensim_agent.closing's budget: well under play_launch's 2 s + 5 s to SIGKILL
    assert (L.CLOSE_BUDGET, L.JOIN_TIMEOUT) == (3.0, 1.0)


def test_a_stuck_close_step_costs_the_budget_and_no_more():
    import threading
    release = threading.Event()
    done = []
    t0 = time.monotonic()
    ok = L.close_in_order([("stuck", lambda: release.wait(30)),
                           ("next", lambda: done.append(1))], budget=0.2)
    assert not ok and time.monotonic() - t0 < 10.0
    release.set()


@pytest.mark.parametrize("hold", [0.3, 60.0])
def test_close_waits_for_the_spin_thread_within_its_join(tmp_path, monkeypatch, hold):
    """The node's own executor, its spin() lingering after it returns (a woken thread taking
    the GIL back, the window scensim issue 401's pilot aborted in): close returns once the spin
    thread is gone, or after its join when it never ends, and ends the context it started."""
    rclpy = pytest.importorskip("rclpy")
    import threading
    from rclpy.executors import Executor
    release = threading.Event()
    original = Executor.spin

    def spin(self):
        original(self)
        release.wait(hold)

    monkeypatch.setattr(Executor, "spin", spin)
    rclpy.init(args=node_params(tmp_path))
    try:
        node = L.Node()
        ex = L.executor()
        ex.add_node(node)
        spinner = threading.Thread(target=ex.spin, daemon=True)
        spinner.start()
        done = threading.Event()
        threading.Thread(target=lambda: (L.close(ex, spinner, node, owns_context=True),
                                         done.set()), daemon=True).start()
        assert done.wait(10 * L.CLOSE_BUDGET), "close hung"
        assert spinner.is_alive() == (hold > L.JOIN_TIMEOUT)
        assert not rclpy.ok()
        assert nodes_left_over() == []
    finally:
        release.set()
        rclpy.try_shutdown()


@pytest.mark.parametrize("sig", ["SIGINT", "SIGTERM"])
def test_the_node_closes_in_order_on_a_stop_signal(tmp_path, sig):
    """As play_launch stops it: exit 0, no traceback, no abort, within the close budget; the
    log says it closed in order."""
    pytest.importorskip("rclpy")
    import os
    import signal
    import subprocess
    import sys
    log = tmp_path / "node.log"
    with open(log, "w") as out:
        p = subprocess.Popen([sys.executable, str(PROFILE / "scripts" / "lane_height_check"),
                              *node_params(tmp_path)], stdout=out, stderr=subprocess.STDOUT,
                             env=dict(os.environ, PYTHONUNBUFFERED="1"))
    try:
        load = max(1.0, os.getloadavg()[0] / (os.cpu_count() or 1))
        deadline = time.monotonic() + 120.0 * load
        while "map loaded" not in log.read_text() and time.monotonic() < deadline:
            assert p.poll() is None, log.read_text()
            time.sleep(0.2)
        time.sleep(1.0)
        p.send_signal(getattr(signal, sig))
        rc = p.wait(timeout=(L.CLOSE_BUDGET + 10.0) * load)
    finally:
        if p.poll() is None:
            p.kill()
    text = log.read_text()
    assert rc == 0, text
    assert "Traceback" not in text and "terminate called" not in text, text
    assert "closed in order" in text, text
