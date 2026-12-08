import numpy as np

from scout_sim.map_roam import FreeMap
from scout_sim.mapping_mission import Mission


def make_map(cells):
    return FreeMap(cells.ravel(), cells.shape[1], cells.shape[0], .05, (-1.5, -1.5, 0.))


def test_roam_stays_in_known_free_space_and_cannot_cross_wall():
    cells = np.zeros((60, 100), dtype=np.int8)
    cells[:, 50] = 100
    cells[48:, :] = -1
    grid = make_map(cells)
    path = grid.route((0., 0., 0.), None)
    assert path and all(x < .56 and y < .46 for x, y in path)
    assert not grid.clear((0., 0.), (1.7, 0.))
    assert not grid.clear((0., 0.), (0., .85))
    assert not grid.available(grid.cell((.65, 0.)))


def test_closed_map_follow_loss_resumes_wander_and_new_obstacle_stops():
    mission = Mission()
    mission.closed = True
    pose = (0., 0., 0.)
    cells = np.zeros((70, 105), dtype=np.int8)
    cells[[0, -1], :] = cells[:, [0, -1]] = 100
    mission.grid = make_map(cells)
    state, speed, _ = mission.step(0., pose, None, True)
    assert state == 'wandering' and 0 < speed <= .12
    assert mission.roam.goal and mission.roam.goal[0] > 1.
    target = {'selected_id': 1, 'control_state': 'following', 'command': [.1, 0.]}
    assert mission.step(.1, pose, target, True) == ('target_acquired', 0., 0.)
    assert mission.step(.15, pose, target, True) == ('following', .1, 0.)
    assert mission.step(.2, pose, dict(target, control_state='target_missing'), True) == ('target_lost', 0., 0.)
    assert mission.step(.25, pose, None, True) == ('stopping_before_wander', 0., 0.)
    assert mission.step(.8, pose, None, True)[0] == 'wandering'
    cells[30, 34] = 100
    mission.grid = make_map(cells)
    assert mission.step(.85, pose, None, True) == ('wander_blocked', 0., 0.)
    assert mission.step(.9, pose, target, True) == ('target_acquired', 0., 0.)
    assert mission.step(.95, pose, target, True) == ('follow_blocked_by_map', 0., 0.)


def test_frontier_candidates_do_not_cross_a_wall_or_need_a_prescribed_route():
    from scout_sim.frontier_explore import frontiers

    cells = np.full((120, 132), -1, dtype=np.int8)
    cells[12:100, 12:78] = 0
    cells[11, 11:79] = cells[100, 11:79] = 100
    cells[11:101, 11] = cells[11:101, 78] = 100
    for doorway in (30, 65):
        modified = cells.copy()
        modified[doorway:doorway+21, 78:85] = 0
        grid = make_map(modified)
        goals, pending, _ = frontiers(grid, (0., 0., 0.))
        assert pending == 1 and goals
        assert all(grid.sight_clear(g, e) and grid.available(grid.cell(g)) for g, e in goals)
        assert all(grid.cell(e)[1] in range(doorway-1, doorway+22) for _, e in goals)
    goals, pending, _ = frontiers(make_map(cells), (0., 0., 0.))
    assert not goals and pending == 0


def test_return_path_goes_around_wall_and_will_not_cross_unknown():
    cells = np.zeros((100, 110), dtype=np.int8)
    cells[:63, 50] = 100
    grid = make_map(cells)
    pose, home = (0., 0., 0.), (2.25, 0.)
    path = grid.route_to(pose, home)
    assert not grid.clear(pose[:2], home)
    assert path and max(y for _, y in path) > 1.9
    assert all(grid.clear(a, b) for a, b in zip([pose[:2], *path], path))
    cells[63:, 50] = -1
    assert not make_map(cells).route_to(pose, home)


def test_only_unknown_cells_under_the_observed_simulated_footprint_are_filled():
    args = (100, 80, .05, (-1.5, -1.5, 0.))
    cells = np.zeros((80, 100), dtype=np.int8)
    cells[28:33, 28:33] = -1
    covered = [(0., 0., 0.), (0., 0., np.pi/2)]
    assert not FreeMap(cells.ravel(), *args).available((30, 30))
    assert FreeMap(cells.ravel(), *args, traversed=covered).available((30, 30))
    cells[30, 31] = 100
    grid = FreeMap(cells.ravel(), *args, traversed=covered)
    assert not grid.available((30, 30))
    assert not grid.scan_clear((0., 0., 0.))


def test_wander_drops_a_goal_when_base_makes_no_progress():
    from scout_sim.map_roam import Roam

    grid = make_map(np.zeros((90, 105), dtype=np.int8))
    wander = Roam(.12)
    pose = (0., 0., 0.)
    assert wander.step(0., pose, grid)[1] > 0.
    previous = wander.goal
    assert wander.step(6.1, pose, grid) == ('wander_blocked', 0., 0.)
    assert wander.reason == 'no_motion_progress' and wander.goal is None
    assert wander.step(6.8, pose, grid)[0] == 'wandering'
    assert np.linalg.norm(np.subtract(wander.goal, previous)) >= .45


def test_wander_escapes_wall_padding_without_an_aligned_trail_and_resumes():
    from scout_sim.map_roam import Roam

    cells = np.zeros((120, 132), dtype=np.int8)
    cells[94:, :] = 100
    grid = make_map(cells)
    blocked = (-.065, 2.755, 1.076)
    assert not grid.available(grid.cell(blocked))
    roam = Roam(.12)
    assert roam.step(0., blocked, grid) == ('wander_recovering', -.055, 0.)
    assert roam.step(1.5, (-.11, 2.62, 1.076), grid)[0] == 'wandering'

    # A new obstacle or missing map data behind the robot must not be crossed.
    cells[72:83, :] = -1
    unknown = make_map(cells)
    assert not unknown.escape_clear(blocked, -.28)
    assert Roam(.12).step(2., blocked, unknown) == ('wander_blocked', 0., 0.)
