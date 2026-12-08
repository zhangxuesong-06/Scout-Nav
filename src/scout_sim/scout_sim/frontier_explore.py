"""Explore free/unknown boundaries of the currently connected occupancy grid."""
import math

import numpy as np
from scipy import ndimage

from .map_roam import Roam, angle


CONNECTIVITY = ndimage.generate_binary_structure(2, 1)
MIN_FRONTIER_LENGTH = .25
MIN_UNKNOWN_AREA = .15  # Ignore small enclosed RGB-D raster holes.
STABLE_SECONDS = 4.


def frontiers(grid, pose):
    """Return (boundary points with a visible approach, pending count, known m²).

    Use raw observations for coverage; the trail under the simulated chassis
    may inform driving clearance, but cannot mark unknown space as surveyed.
    """
    ix, iy = grid.cell(pose)
    h, w = grid.free.shape
    if not (0 <= ix < w and 0 <= iy < h and grid.known_free[iy, ix]):
        return [], None, 0.
    seed = np.zeros_like(grid.free)
    seed[iy, ix] = True
    known = ndimage.binary_propagation(seed, mask=grid.known_free, structure=CONNECTIVITY)
    safe = (ndimage.binary_propagation(seed, mask=grid.free, structure=CONNECTIVITY)
            if grid.available((ix, iy)) else np.zeros_like(known))
    # Pad with unknown: a bare edge of a grid cropped to the known area is
    # still an unexplored boundary. Occupied borders do not generate goals.
    unknown = np.pad(grid.unknown, 1, constant_values=True)
    unknown_labels, _ = ndimage.label(unknown, structure=CONNECTIVITY)
    sizeable = np.bincount(unknown_labels.ravel()) * grid.r**2 >= MIN_UNKNOWN_AREA
    sizeable[0] = False
    sizeable[unknown_labels[0, 0]] = True
    unknown = sizeable[unknown_labels]
    adjacent_unknown = unknown[:-2, 1:-1] | unknown[2:, 1:-1] | unknown[1:-1, :-2] | unknown[1:-1, 2:]
    borders = known & grid.observed_free & adjacent_unknown
    labels, _ = ndimage.label(borders, structure=np.ones((3, 3), dtype=bool))
    counts = np.bincount(labels.ravel())
    minimum = max(2, math.ceil(MIN_FRONTIER_LENGTH / grid.r))
    # Use distance-to-component only to shortlist viewpoints. Ray test below
    # avoids recruiting a goal across an intervening wall.
    if safe.any():
        distance, nearest = ndimage.distance_transform_edt(~safe, sampling=grid.r, return_indices=True)
    candidates = []
    pending = 0
    for label, bounds in enumerate(ndimage.find_objects(labels), 1):
        if bounds is None or counts[label] < minimum:
            continue
        pending += 1
        if not safe.any():
            continue
        ys, xs = np.where((labels[bounds] == label) & (distance[bounds] <= 1.30))
        goals = {}
        for y, x in zip(ys + bounds[0].start, xs + bounds[1].start):
            row, col = nearest[:, y, x]
            approach, edge = grid.point((col, row)), grid.point((x, y))
            if (col, row) in goals or not grid.sight_clear(approach, edge):
                continue
            goals[col, row] = edge
        candidates.extend((grid.point(cell), edge) for cell, edge in goals.items())
    return candidates, pending, float(np.count_nonzero(known & grid.observed_free) * grid.r**2)


class FrontierExplore:
    def __init__(self):
        self.tracker = Roam(.16)
        self.scan_tracker = Roam(.10)
        self.relocate = False
        self.closed = False
        self.reason = None
        self.pending = None
        self.known_area = 0.
        self.grid = None
        self.key = None
        self.viewpoint = None
        self.edge = None
        self.observe_until = 0.
        self.retry = 0.
        self.rejected = []
        self.reset_scan()

    @property
    def goal(self):
        return self.tracker.goal

    def reset_scan(self):
        self.scan_yaw = None
        self.swept = 0.
        self.stable_at = None
        self.scan_progress = None
        self.scan_finished_at = None

    def suspend(self):
        self.tracker.reset()
        self.scan_tracker.reset()
        self.relocate = False
        self.viewpoint = self.edge = None
        self.reset_scan()

    def refresh(self, pose, grid):
        key = grid.cell(pose)
        if self.grid is not grid or self.key != key:
            self.grid, self.key = grid, key
            self.candidates, self.pending, self.known_area = frontiers(grid, pose)

    def scan(self, pose, grid):
        if not grid.scan_clear(pose):
            return 'scan_not_safe', 0.
        if self.scan_yaw is not None:
            self.swept = max(0., self.swept + angle(pose[2] - self.scan_yaw))
        self.scan_yaw = pose[2]
        return 'checking_boundaries', .42 if self.swept < 2*math.pi - .06 else 0.

    def relocate_scan(self, now, pose, grid):
        tracker = self.scan_tracker
        self.reset_scan()
        if not grid.available(grid.cell(pose)):
            state, speed, turn = tracker.step(now, pose, grid)
            self.reason = 'leaving_scan_margin' if state == 'wander_recovering' else tracker.reason
            return ('relocating_scan' if state == 'wander_recovering' else 'explore_blocked'), speed, turn
        if (tracker.goal is not None and math.dist(pose[:2], tracker.goal) <= .14
                and grid.scan_clear(pose, margin=.02)):
            self.relocate = False
            tracker.reset()
            self.reason = 'scan_position_reached'
            return 'relocating_scan', 0., 0.
        if tracker.goal is None:
            if now >= tracker.retry:
                rejected = [point for until, point in tracker.rejected if now < until]
                tracker.path = grid.scan_route(pose, rejected)
                tracker.retry = now + .6
            if tracker.goal is None:
                self.reason = 'scan_route_unavailable'
                return 'explore_blocked', 0., 0.
        goal = tracker.goal
        state, speed, turn = tracker.follow_path(now, pose, grid)
        if state != 'wandering':
            self.reason = tracker.reason
            return 'explore_blocked', 0., 0.
        # A route can move away from a wall before rotating. Near an
        # obstacle, verify the requested short turn against the actual
        # oriented footprint instead of assuming the whole circle is clear.
        if turn and not grid.scan_clear(pose):
            if speed and grid.motion_clear(pose, speed, 0.):
                self.reason = 'moving_to_scan_position'
                return 'relocating_scan', speed, 0.
            if speed or not grid.escape_clear(pose, 0., heading=turn * .6):
                tracker.fail(now, 'scan_route_turn_unsafe', goal)
                self.reason = tracker.reason
                return 'explore_blocked', 0., 0.
        self.reason = 'moving_to_scan_position'
        return 'relocating_scan', speed, turn

    def step(self, now, pose, grid, slam_frame=None, clock=None):
        clock = now if clock is None else clock
        if grid is None:
            self.suspend()
            return 'explore_blocked', 0., 0.
        self.refresh(pose, grid)
        if self.pending == 0 and self.known_area >= 1.0:
            self.tracker.reset()
            self.viewpoint = self.edge = None
            if not grid.scan_clear(pose) or not grid.available(grid.cell(pose)):
                self.relocate = True
            if self.relocate:
                return self.relocate_scan(now, pose, grid)
            if self.stable_at is None:
                self.reset_scan()
            if self.stable_at is None or abs(self.known_area - self.stable_at[1]) > .15:
                self.stable_at = clock, self.known_area
            self.reason, turn = self.scan(pose, grid)
            if turn:
                if self.scan_progress is None or self.swept - self.scan_progress[1] >= .12:
                    self.scan_progress = clock, self.swept
                elif clock - self.scan_progress[0] >= 5.:
                    self.relocate = True
                    self.reason = 'scan_no_rotation_progress'
                    return 'relocating_scan', 0., 0.
                return 'checking_map', 0., turn
            # RTAB-Map does not republish an unchanged occupancy grid. Use
            # a processed RGB-D timestamp after the sweep, while the latest
            # available grid still has no frontier and stable free area.
            if self.scan_finished_at is None:
                self.scan_finished_at = clock
            if (clock - self.stable_at[0] >= STABLE_SECONDS and slam_frame is not None
                    and slam_frame > self.scan_finished_at):
                self.closed = True
                self.reason = 'no_reachable_frontiers'
                return 'map_closed', 0., 0.
            self.reason = 'waiting_for_post_scan_slam'
            return 'checking_map', 0., 0.
        if self.relocate:
            self.relocate = False
            self.scan_tracker.reset()
        self.stable_at = None
        if self.closed:
            self.closed = False
            self.suspend()
        if self.viewpoint is not None:
            if math.dist(pose[:2], self.viewpoint) <= .16:
                error = angle(math.atan2(self.edge[1]-pose[1], self.edge[0]-pose[0]) - pose[2])
                if abs(error) > .18 and grid.scan_clear(pose) and now < self.observe_until:
                    self.reason = 'facing_frontier'
                    return 'observing_frontier', 0., max(-.35, min(.35, error))
                if now >= self.observe_until or abs(error) <= .18:
                    if now < self.observe_until and any(math.dist(self.edge, edge) < .27 for _, edge in self.candidates):
                        self.reason = 'waiting_for_frontier_update'
                        return 'observing_frontier', 0., 0.
                    self.rejected.append((now + 16., self.viewpoint))
                    self.suspend()
            elif self.goal:
                state, speed, turn = self.tracker.follow_path(now, pose, grid)
                if state == 'wandering':
                    self.observe_until = now + 4.
                    self.reason = 'approaching_frontier'
                    return 'exploring_frontier', speed, turn
                self.rejected.append((now + 16., self.viewpoint))
                self.suspend()
                self.retry = now + .4
                self.reason = 'replanning_frontier'
                return 'explore_blocked', 0., 0.
        if not grid.available(grid.cell(pose)):
            state, speed, turn = self.tracker.step(now, pose, grid)
            self.reason = self.tracker.reason
            if state == 'wander_recovering':
                return 'explore_recovering', speed, turn
            if not grid.scan_clear(pose):
                return 'explore_blocked', 0., 0.
        if now >= self.retry and self.candidates:
            self.rejected = [(until, point) for until, point in self.rejected if now < until]
            for goal, edge in sorted(self.candidates, key=lambda pair: (
                    math.dist(pose[:2], pair[0]) - .30*math.cos(angle(
                        math.atan2(pair[0][1]-pose[1], pair[0][0]-pose[0])-pose[2])))):
                if any(math.dist(goal, old) < .30 for _, old in self.rejected):
                    continue
                path = grid.route_to(pose, goal)
                if path or math.dist(pose[:2], goal) <= .16:
                    self.viewpoint, self.edge, self.tracker.path = goal, edge, path
                    self.observe_until = now + 4.
                    self.reset_scan()
                    self.reason = 'frontier_selected'
                    return 'exploring_frontier', 0., 0.
            self.retry = now + .5
        self.reason, turn = self.scan(pose, grid)
        if not turn:
            self.reason = 'frontiers_unresolved' if self.pending else 'insufficient_map'
        return ('explore_scanning' if turn else 'explore_blocked'), 0., turn
