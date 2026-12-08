import math
from types import SimpleNamespace as NS

import numpy as np
from std_srvs.srv import Trigger

from scout_sim.map_roam import FreeMap
from scout_sim.mapping_mission import MappingMission, Mission, fresh_vision, simulation_domain


def open_map():
    return FreeMap(np.zeros(120**2, dtype=np.int8), 120, 120, .05, (-3., -3., 0.))


def test_follow_takeover_stops_on_loss_then_replans_for_closure():
    mission = Mission()
    mission.grid = open_map()
    pose = (0., 0., 0.)
    assert mission.step(0., pose, None, True)[0] == 'exploring_frontier'
    tracking = dict(selected_id=2, control_state='following', command=[.25, -.50])
    assert mission.step(2., pose, tracking, True) == ('target_acquired', 0., 0.)
    assert mission.explore.goal is None
    assert mission.step(2.05, pose, tracking, True) == ('following', .14, -.35)
    assert mission.step(2.1, pose, dict(tracking, control_state='distance_hold'), True) == (
        'distance_hold', 0., 0.)
    assert mission.step(3., pose, dict(tracking, control_state='target_missing'), True) == (
        'target_lost', 0., 0.)
    assert mission.step(3.2, pose, None, True) == ('stopping_before_mapping', 0., 0.)
    assert mission.step(3.8, pose, None, True)[0] == 'exploring_frontier'
    assert mission.explore.viewpoint is not None


def test_manual_cancel_stops_immediately_and_resumes_exploration(monkeypatch):
    mission = Mission()
    mission.grid = open_map()
    pose = (0., 0., 0.)
    vision = dict(selected_id=0, control_state='following', command=[.14, .1])
    assert mission.step(1., pose, None, True)[0] == 'exploring_frontier'
    assert mission.step(2., pose, vision, True)[0] == 'target_acquired'
    assert mission.step(2.1, pose, vision, True)[0] == 'following'

    commands, notifications = [], []
    node = NS(mission=mission, commands=NS(publish=commands.append),
              cancelled_target_pub=NS(publish=notifications.append))
    monkeypatch.setattr('scout_sim.mapping_mission.time.monotonic', lambda: 2.2)
    response = MappingMission.cancel_follow(node, Trigger.Request(), Trigger.Response())
    assert response.success and notifications[0].data == 0
    assert commands[0].linear.x == commands[0].angular.z == 0.
    assert not MappingMission.cancel_follow(node, Trigger.Request(), Trigger.Response()).success
    assert len(commands) == len(notifications) == 1

    other = dict(vision, selected_id=1)
    assert mission.step(2.3, pose, vision, True) == ('target_cancelled', 0., 0.)
    assert mission.step(2.4, pose, other, True) == ('target_cancelled', 0., 0.)
    state, speed, _ = mission.step(2.8, pose, vision, True)
    assert state == 'exploring_frontier' and mission.explore.viewpoint is not None
    assert mission.step(3., pose, other, True) == ('target_acquired', 0., 0.)


def enclosed_map(door=False):
    cells = np.full((120, 120), -1, dtype=np.int8)
    cells[20:100, 20:77] = 0
    cells[19, 19:78] = cells[100, 19:78] = 100
    cells[19:101, 19] = cells[19:101, 77] = 100
    if door:
        cells[47:73, 77:82] = 0
    return FreeMap(cells.ravel(), 120, 120, .05, (-3., -3., 0.))


def test_enclosed_map_requires_slam_after_sweep_even_when_grid_is_unchanged():
    mission = Mission()
    mission.grid = enclosed_map()
    pose = (0., 0., 0.)
    assert mission.step(0., pose, None, True, slam_frame=0.)[0] == 'checking_map'
    for n in range(1, 16):
        mission.step(float(n), (0., 0., n*.43), None, True, slam_frame=0.)
    assert mission.explore.pending == 0 and not mission.closed
    assert mission.step(16., pose, None, True, slam_frame=14.9) == ('checking_map', 0., 0.)
    assert mission.explore.reason == 'waiting_for_post_scan_slam'
    assert mission.step(16.5, pose, None, True, slam_frame=16.) == ('map_closed', 0., 0.)
    assert mission.step(17., pose, None, True, slam_frame=110)[0] == 'wandering'
    mission.grid = enclosed_map(door=True)
    assert mission.step(18., pose, None, True, slam_frame=120) == ('map_reopened', 0., 0.)
    assert mission.step(19., pose, None, True, slam_frame=120)[0] == 'exploring_frontier'


def test_unsafe_verification_spot_relocates_and_only_closes_after_rescan():
    mission = Mission()
    grid = mission.grid = enclosed_map()
    # Center is in the planning mask, but outside the stricter clearance
    # for a full rotation, as in the user’s stall at 0.50 m from the wall.
    pose = (.374, 0., math.pi)
    assert grid.available(grid.cell(pose)) and not grid.scan_clear(pose)
    states = set()
    for n in range(250):
        state, speed, turn = mission.step(n*.1, pose, None, True, slam_frame=n*.1 - .02)
        states.add(state)
        if state == 'map_closed':
            break
        x, y, yaw = pose
        pose = (x + .1*speed*math.cos(yaw + .05*turn),
                y + .1*speed*math.sin(yaw + .05*turn), yaw + .1*turn)
    assert states == {'relocating_scan', 'checking_map', 'map_closed'}
    assert mission.closed and grid.scan_clear(pose)


def test_verification_replans_if_spin_command_produces_no_rotation():
    mission = Mission()
    mission.grid = enclosed_map()
    pose = (0., 0., 0.)
    assert mission.step(0., pose, None, True, slam_frame=1)[0] == 'checking_map'
    assert mission.step(5.1, pose, None, True, slam_frame=2) == ('relocating_scan', 0., 0.)
    assert mission.explore.reason == 'scan_no_rotation_progress'
    assert mission.step(5.2, pose, None, True, slam_frame=3)[0] == 'relocating_scan'
    assert mission.explore.scan_tracker.goal is not None and not mission.closed


def test_open_door_does_not_close_even_when_the_grid_temporarily_stops_growing():
    mission = Mission()
    mission.grid = enclosed_map(door=True)
    pose = (0., 0., 0.)
    for n in range(45):
        state, *_ = mission.step(float(n), pose, None, True, slam_frame=n+1)
        assert state not in ('map_closed', 'wandering')
    assert not mission.closed and mission.explore.pending == 1


def test_old_or_future_images_cannot_keep_the_simulation_following():
    assert fresh_vision(5., 20., 4.9, 19.9)
    assert not fresh_vision(5., 20., 4.3, 19.9)  # Clock paused; no newer message.
    assert not fresh_vision(5., 20., 4.9, 19.)  # Newly received old frame.
    assert not fresh_vision(5., 20., 4.9, 21.)  # Old simulation's frame after reset.
    mission = Mission()
    mission.grid = open_map()
    vision = dict(selected_id=1, control_state='following', command=[.1, 0.])
    pose = (0., 0., 0.)
    mission.step(4., pose, vision, True)
    assert mission.step(4.1, pose, vision, True)[1] > 0
    assert mission.step(5., pose, None, True) == ('stopping_before_mapping', 0., 0.)
    assert mission.step(5.6, pose, None, True)[0] == 'exploring_frontier'


def test_mapping_requires_a_reserved_simulation_domain(monkeypatch):
    monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    assert not simulation_domain()
    monkeypatch.setenv('ROS_DOMAIN_ID', '0')
    assert not simulation_domain()
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    assert simulation_domain()
