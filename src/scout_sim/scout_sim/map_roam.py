"""Small, simulation-only planner over the current RTAB-Map occupancy grid."""
from collections import deque
import math

import numpy as np


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class FreeMap:
    def __init__(self, data, width, height, resolution, origin, clearance=.48, traversed=()):
        if not (width > 0 and height > 0 and resolution > 0
                and all(map(math.isfinite, (*origin, resolution)))):
            raise ValueError('Invalid occupancy grid metadata')
        self.r, self.origin = resolution, origin
        self.cos, self.sin = math.cos(origin[2]), math.sin(origin[2])
        self.clearance = clearance
        # Unknown, occupied, and off-map cells are unavailable. Inflate by the
        # Scout's simulated circumscribed collision radius plus a small margin.
        cells = np.asarray(data, dtype=np.int8).reshape(height, width)
        self.occupied = cells > 0
        self.unknown = cells < 0
        self.observed_free = cells == 0
        free = self.observed_free.copy()
        for pose in traversed:
            # The RGB-D camera cannot observe under the chassis. Use only the
            # simulated chassis footprint and never overwrite a known obstacle.
            cx, cy = self.cell(pose)
            radius = math.ceil(.32 / resolution)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            for iy in range(max(0, cy-radius), min(height, cy+radius+1)):
                for ix in range(max(0, cx-radius), min(width, cx+radius+1)):
                    if free[iy, ix] or cells[iy, ix] >= 0:
                        continue
                    x, y = self.point((ix, iy))
                    dx, dy = x - pose[0], y - pose[1]
                    if abs(c*dx + s*dy) <= .26 and abs(-s*dx + c*dy) <= .18:
                        free[iy, ix] = True
        radius = math.ceil(clearance / resolution)
        padded = np.pad(free, radius, constant_values=False)
        self.free = free.copy()
        for y in range(-radius, radius + 1):
            for x in range(-radius, radius + 1):
                if math.hypot(x, y) * resolution <= clearance:
                    self.free &= padded[radius+y:radius+y+height, radius+x:radius+x+width]
        self.interior = self.free.copy()
        # Prefer goals with a buffer beyond the hard clearance. Keep narrow
        # passages available when there is no more central alternative.
        margin = math.ceil(.15 / resolution)
        safe = np.pad(self.free, margin, constant_values=False)
        self.interior &= (safe[:-2*margin, margin:margin+width]
                          & safe[2*margin:, margin:margin+width]
                          & safe[margin:margin+height, :-2*margin]
                          & safe[margin:margin+height, 2*margin:])
        self.known_free = free

    def cell(self, xy):
        x, y = xy[0] - self.origin[0], xy[1] - self.origin[1]
        return (math.floor((self.cos*x + self.sin*y) / self.r),
                math.floor((-self.sin*x + self.cos*y) / self.r))

    def point(self, cell):
        x, y = ((v + .5) * self.r for v in cell)
        return (self.origin[0] + self.cos*x - self.sin*y,
                self.origin[1] + self.sin*x + self.cos*y)

    def available(self, c):
        x, y = c
        h, w = self.free.shape
        return 0 <= x < w and 0 <= y < h and self.free[y, x]

    def clear(self, a, b):
        # Sample the segment at a fraction of a cell; also check both cells
        # flanking every diagonal transition to avoid slipping through corners.
        samples = max(1, math.ceil(math.dist(a, b) / (.25 * self.r)))
        prev = self.cell(a)
        for i in range(samples + 1):
            t = i / samples
            cell = self.cell((a[0] + t*(b[0]-a[0]), a[1] + t*(b[1]-a[1])))
            if (not self.available(cell) or (cell[0] != prev[0] and cell[1] != prev[1]
                    and not (self.available((cell[0], prev[1])) and self.available((prev[0], cell[1]))))):
                return False
            prev = cell
        return True

    def sight_clear(self, a, b):
        steps = max(1, math.ceil(math.dist(a, b) / (.3*self.r)))
        h, w = self.known_free.shape
        for i in range(steps + 1):
            t = i / steps
            x, y = self.cell((a[0] + t*(b[0]-a[0]), a[1] + t*(b[1]-a[1])))
            if not (0 <= x < w and 0 <= y < h and self.known_free[y, x]):
                return False
        return True

    def route(self, pose, previous_goal, rejected=()):
        def score(point, separation, length):
            if any(math.dist(point, old) < .45 for old in rejected):
                return -math.inf
            direction = math.atan2(point[1]-pose[1], point[0]-pose[0])
            novelty = .18 * min(1., math.dist(point, previous_goal)) if previous_goal is not None else 0.
            x, y = self.cell(point)
            return (separation + .45 * math.cos(direction-pose[2]) - .3 * (length-separation)
                    + novelty + (1.10 if self.interior[y, x] else 0.))

        return self.select_route(pose, score)

    def select_route(self, pose, score, max_length=1.65, min_separation=.40):
        start = self.cell(pose)
        if not self.available(start):
            return []
        parent = {start: None}
        queue = deque([(start, 0)])
        best, best_score = None, -math.inf
        while queue:
            c, steps = queue.popleft()
            p = self.point(c)
            separation = math.dist(p, pose[:2])
            length = steps * self.r
            if c != start and separation >= min_separation:
                value = score(p, separation, length)
                if value > best_score:
                    best, best_score = c, value
            if length + self.r > max_length + 1e-9:
                continue
            for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
                next_cell = c[0]+dx, c[1]+dy
                if next_cell not in parent and self.available(next_cell):
                    parent[next_cell] = c
                    queue.append((next_cell, steps+1))
        result = []
        while best is not None and best != start:
            result.append(self.point(best))
            best = parent[best]
        return result[::-1]

    def route_to(self, pose, goal, max_length=14.):
        return self.select_route(pose, lambda p, _, length: (
            -length - math.dist(p, goal) if math.dist(p, goal) <= .16 else -math.inf),
            max_length=max_length, min_separation=0.)

    def scan_route(self, pose, rejected=()):
        """Find the shortest safe path to a spot with room for a full turn."""
        def score(point, separation, length):
            if (any(math.dist(point, old) < .35 for old in rejected)
                    or not self.scan_clear(point, margin=.18)):
                return -math.inf
            direction = math.atan2(point[1] - pose[1], point[0] - pose[0])
            return .25 * math.cos(direction - pose[2]) - length

        return self.select_route(pose, score, max_length=2.5, min_separation=.30)

    def scan_clear(self, pose, margin=0.):
        # The real simulated spawn is known to fit. Allow only a stationary
        # sweep to resolve unobserved cells; a known obstacle still forbids it.
        x, y = self.cell(pose)
        h, w = self.occupied.shape
        radius = self.clearance + self.r / 2 + margin
        n = math.ceil(radius / self.r)
        return not any(self.occupied[iy, ix]
                       and math.dist(self.point((ix, iy)), pose[:2]) <= radius
                       for iy in range(max(0, y-n-1), min(h, y+n+2))
                       for ix in range(max(0, x-n-1), min(w, x+n+2)))

    def motion_clear(self, pose, speed, turn):
        x, y, heading = pose
        last = (x, y)
        # Check a short arc ahead of commanded motion; a turn in place still
        # requires a clear footprint. The circumscribed mask covers all yaws.
        for _ in range(6):
            heading += turn * .1
            new = x + speed*.2*math.cos(heading), y + speed*.2*math.sin(heading)
            if not self.clear(last, new):
                return False
            x, y = new
            last = new
            heading += turn * .1
        return True

    def footprint_constraints(self, pose, pad):
        # Simulated 0.784 x 0.497 m wheel envelope, including the chassis.
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        h, w = self.known_free.shape
        n = math.ceil((.47 + pad) / self.r) + 1
        ix, iy = self.cell(pose)
        blocked = set()
        for row in range(iy - n, iy + n + 1):
            for col in range(ix - n, ix + n + 1):
                if 0 <= col < w and 0 <= row < h and self.known_free[row, col]:
                    continue
                a, b = self.point((col, row))
                dx, dy = a-x, b-y
                if abs(c*dx + s*dy) <= .40 + pad and abs(-s*dx + c*dy) <= .255 + pad:
                    blocked.add((col, row))
        return blocked

    def escape_clear(self, pose, distance, heading=None):
        # If the inflated mask moved onto the base, allow a straight exit
        # only when no new blocked cell enters the footprint. Initially
        # overlapping raster padding may only move outwards, never inwards.
        # No exception for unknown cells, or occupied cell centers.
        x, y, yaw = pose
        pad = self.r / math.sqrt(2.)
        if self.footprint_constraints(pose, 0.):
            return False
        fringe = self.footprint_constraints(pose, pad)
        c, s = math.cos(yaw), math.sin(yaw)
        h, w = self.known_free.shape
        for cell in fringe:
            a, b = self.point(cell)
            col, row = cell
            if (heading is not None or not (0 <= col < w and 0 <= row < h and self.occupied[row, col])
                    or distance * (c*(a-x) + s*(b-y)) >= 0.):
                return False
        steps = max(1, math.ceil(max(abs(distance), .47*abs(heading or 0.)) / (.4*self.r)))
        for i in range(1, steps + 1):
            d = distance * i / steps
            next_pose = x + d*c, y + d*s, yaw + (heading or 0.) * i / steps
            hit = self.footprint_constraints(next_pose, pad)
            if not hit.issubset(fringe):
                return False
            fringe = hit
        return True

    def escape(self, pose):
        # Search both directions first, then check a swept, low-speed turn
        # toward a free cell when a straight escape is unavailable.
        x, y, yaw = pose
        for delta in (0., .35, -.35, .70, -.70, 1.05, -1.05, 1.40, -1.40):
            facing = yaw + delta
            for step in (-.23, .23, -.35, .35):
                dest = x + step * math.cos(facing), y + step * math.sin(facing)
                if not self.available(self.cell(dest)) or not self.escape_clear((x, y, facing), step):
                    continue
                if not delta:
                    return math.copysign(.055, step), 0.
                if self.escape_clear(pose, 0., delta):
                    return 0., math.copysign(.22, delta)
        return None


class Roam:
    def __init__(self, speed):
        self.speed = speed
        self.path = []
        self.previous_goal = None
        self.retry = 0.
        self.reason = None
        self.rejected = deque(maxlen=6)
        self.progress = None
        self.retreat = None
        self.scan_yaw = None
        self.scanned = 0.

    @property
    def goal(self):
        return self.path[-1] if self.path else None

    def reset(self):
        self.path = []
        self.retry = 0.
        self.progress = None
        self.retreat = None

    def fail(self, now, reason, goal):
        if goal is not None:
            self.rejected.append((now + 25., goal))
        self.reset()
        self.retry = now + .5
        self.reason = reason
        return 'wander_blocked', 0., 0.

    def recover(self, now, pose, grid):
        if self.retreat is None:
            self.retreat = now, pose
        start, origin = self.retreat
        if math.dist(pose[:2], origin[:2]) > .42 or now - start > 16.:
            self.reason = 'escape_timeout'
            return 'wander_blocked', 0., 0.
        command = grid.escape(pose)
        if command is None:
            self.reason = 'no_safe_escape'
            self.retry = now + .5
            return 'wander_blocked', 0., 0.
        self.reason = 'leaving_map_margin'
        return 'wander_recovering', *command

    def step(self, now, pose, grid):
        if grid is None:
            self.reset()
            self.reason = 'no_map'
            return 'wander_blocked', 0., 0.
        if not grid.available(grid.cell(pose)):
            if self.path:
                self.fail(now, 'inside_map_margin', self.goal)
                return 'wander_blocked', 0., 0.
            if now < self.retry:
                return 'wander_blocked', 0., 0.
            return self.recover(now, pose, grid)
        self.retreat = None
        if self.path and math.dist(self.goal, pose[:2]) < .14:
            self.previous_goal = self.goal
            self.reset()
        # Route is reused, but every issued segment is rechecked against the
        # latest occupancy grid (including after visual-follow interruptions).
        if not self.path and now < self.retry:
            return 'wander_blocked', 0., 0.
        if not self.path:
            self.path = grid.route(pose, self.previous_goal, [g for until, g in self.rejected if now < until])
            self.retry = now + .6
        if not self.path:
            # Give the camera another view, but stop after one full sweep if
            # no safe route opened. Keep retrying on new grid frames.
            self.reason = 'no_reachable_goal'
            if self.scan_yaw is not None:
                self.scanned += max(0., angle(pose[2] - self.scan_yaw))
            self.scan_yaw = pose[2]
            if self.scanned < 2*math.pi and grid.motion_clear(pose, 0., .28):
                self.retry = now
                return 'wander_scanning', 0., .28
            return 'wander_blocked', 0., 0.
        self.scan_yaw, self.scanned = None, 0.
        return self.follow_path(now, pose, grid)

    def follow_path(self, now, pose, grid):
        goal = self.goal
        state, speed, turn = self.drive(pose, grid)
        if state == 'wander_blocked':
            return self.fail(now, 'path_obstructed', goal)
        rotating = not speed
        if (self.progress is None or rotating != self.progress[2]
                or (abs(angle(pose[2] - self.progress[1][2])) >= .17 if rotating
                    else math.dist(pose[:2], self.progress[1][:2]) >= .08)):
            self.progress = now, pose, rotating
        elif now - self.progress[0] >= 6.:
            return self.fail(now, 'no_motion_progress', goal)
        self.reason = None
        return state, speed, turn

    def drive(self, pose, grid):
        while len(self.path) > 1 and math.dist(self.path[0], pose[:2]) < .10:
            self.path.pop(0)
        target = None
        for point in self.path:
            distance = math.dist(pose[:2], point)
            if distance > .55 or not grid.clear(pose[:2], point):
                break
            if distance >= .07:
                target = point
        if target is None:
            self.path = []
            return 'wander_blocked', 0., 0.
        error = angle(math.atan2(target[1]-pose[1], target[0]-pose[0]) - pose[2])
        turn = max(-.35, min(.35, 1.65*error))
        speed = self.speed * math.cos(error) if abs(error) < .22 else 0.
        if not grid.motion_clear(pose, speed, turn):
            self.path = []
            return 'wander_blocked', 0., 0.
        return 'wandering', speed, turn
