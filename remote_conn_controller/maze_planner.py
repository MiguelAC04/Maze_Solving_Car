import collections
import heapq
import json

# Headings: 0 = NORTH (+y), 1 = EAST (+x), 2 = SOUTH (-y), 3 = WEST (-x)
NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
HEADING_NAMES = ["NORTH", "EAST", "SOUTH", "WEST"]
HEADING_SYMBOLS = ["▲", "►", "▼", "◄"]
DELTAS = {
    NORTH: (0, 1),
    EAST: (1, 0),
    SOUTH: (0, -1),
    WEST: (-1, 0)
}
OPPOSITE = {
    NORTH: SOUTH,
    EAST: WEST,
    SOUTH: NORTH,
    WEST: EAST
}


class MazeGrid:
    """Represents an interactive 4x4 grid maze with internal and boundary walls."""

    def __init__(self, width=4, height=4):
        self.width = width
        self.height = height
        # Horizontal walls between (x, y) and (x, y+1). Size: width x (height - 1)
        self.h_walls = [[False for _ in range(height - 1)] for _ in range(width)]
        # Vertical walls between (x, y) and (x+1, y). Size: (width - 1) x height
        self.v_walls = [[False for _ in range(height)] for _ in range(width - 1)]

    def has_wall(self, x, y, direction):
        """Returns True if there is a wall in the given direction from (x, y)."""
        if direction == NORTH:
            if y == self.height - 1:
                return True
            return self.h_walls[x][y]
        elif direction == SOUTH:
            if y == 0:
                return True
            return self.h_walls[x][y - 1]
        elif direction == EAST:
            if x == self.width - 1:
                return True
            return self.v_walls[x][y]
        elif direction == WEST:
            if x == 0:
                return True
            return self.v_walls[x - 1][y]
        return True

    def set_wall(self, x, y, direction, is_wall=True):
        """Sets a wall in the given direction from (x, y)."""
        if direction == NORTH and 0 <= y < self.height - 1:
            self.h_walls[x][y] = is_wall
        elif direction == SOUTH and 1 <= y < self.height:
            self.h_walls[x][y - 1] = is_wall
        elif direction == EAST and 0 <= x < self.width - 1:
            self.v_walls[x][y] = is_wall
        elif direction == WEST and 1 <= x < self.width:
            self.v_walls[x - 1][y] = is_wall

    def toggle_wall(self, x, y, direction):
        """Toggles a wall open or closed."""
        current = self.has_wall(x, y, direction)
        self.set_wall(x, y, direction, not current)
        return not current

    def get_neighbors(self, x, y):
        """Returns list of accessible adjacent cells: (nx, ny, direction)."""
        neighbors = []
        for direction, (dx, dy) in DELTAS.items():
            if not self.has_wall(x, y, direction):
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    neighbors.append((nx, ny, direction))
        return neighbors

    def get_expected_percept(self, x, y, heading):
        """
        Returns theoretical walls for (Left, Center, Right) relative to current heading:
        Returns: (has_left_wall: bool, has_front_wall: bool, has_right_wall: bool)
        """
        left_dir = (heading + 3) % 4
        front_dir = heading
        right_dir = (heading + 1) % 4
        return (
            self.has_wall(x, y, left_dir),
            self.has_wall(x, y, front_dir),
            self.has_wall(x, y, right_dir)
        )

    def to_dict(self):
        return {
            "width": self.width,
            "height": self.height,
            "h_walls": self.h_walls,
            "v_walls": self.v_walls
        }

    @classmethod
    def from_dict(cls, data):
        grid = cls(width=data.get("width", 4), height=data.get("height", 4))
        grid.h_walls = data.get("h_walls", grid.h_walls)
        grid.v_walls = data.get("v_walls", grid.v_walls)
        return grid


def manhattan_distance(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def solve_bfs(maze: MazeGrid, start, goal):
    if start == goal:
        return [start]

    queue = collections.deque([start])
    came_from = {start: None}

    while queue:
        current = queue.popleft()
        if current == goal:
            break

        for nx, ny, _ in maze.get_neighbors(current[0], current[1]):
            neighbor = (nx, ny)
            if neighbor not in came_from:
                came_from[neighbor] = current
                queue.append(neighbor)

    if goal not in came_from:
        return None

    path = []
    curr = goal
    while curr is not None:
        path.append(curr)
        curr = came_from[curr]
    path.reverse()
    return path


def solve_dfs(maze: MazeGrid, start, goal):
    if start == goal:
        return [start]

    stack = [start]
    came_from = {start: None}
    visited = set()

    while stack:
        current = stack.pop()
        if current in visited:
            continue
        visited.add(current)

        if current == goal:
            break

        for nx, ny, _ in maze.get_neighbors(current[0], current[1]):
            neighbor = (nx, ny)
            if neighbor not in visited and neighbor not in came_from:
                came_from[neighbor] = current
                stack.append(neighbor)

    if goal not in came_from:
        return None

    path = []
    curr = goal
    while curr is not None:
        path.append(curr)
        curr = came_from[curr]
    path.reverse()
    return path


def solve_astar(maze: MazeGrid, start, goal):
    if start == goal:
        return [start]

    counter = 0
    open_heap = []
    heapq.heappush(open_heap, (0, 0, counter, start))
    came_from = {start: None}
    g_score = {start: 0}

    while open_heap:
        _, current_g, _, current = heapq.heappop(open_heap)

        if current == goal:
            break

        if current_g > g_score.get(current, float('inf')):
            continue

        for nx, ny, _ in maze.get_neighbors(current[0], current[1]):
            neighbor = (nx, ny)
            tentative_g = current_g + 1

            if tentative_g < g_score.get(neighbor, float('inf')):
                g_score[neighbor] = tentative_g
                h = manhattan_distance(neighbor, goal)
                f = tentative_g + h
                counter += 1
                heapq.heappush(open_heap, (f, tentative_g, counter, neighbor))
                came_from[neighbor] = current

    if goal not in came_from:
        return None

    path = []
    curr = goal
    while curr is not None:
        path.append(curr)
        curr = came_from[curr]
    path.reverse()
    return path


def path_to_actions(path, start_heading=NORTH):
    if not path or len(path) < 2:
        return [], [(path[0][0], path[0][1], start_heading)] if path else []

    actions = []
    poses = []
    cur_x, cur_y = path[0]
    cur_heading = start_heading

    poses.append((cur_x, cur_y, cur_heading))

    for nx, ny in path[1:]:
        dx, dy = nx - cur_x, ny - cur_y

        if dx == 0 and dy == 1:
            target_heading = NORTH
        elif dx == 1 and dy == 0:
            target_heading = EAST
        elif dx == 0 and dy == -1:
            target_heading = SOUTH
        elif dx == -1 and dy == 0:
            target_heading = WEST
        else:
            raise ValueError(f"Non-adjacent step from ({cur_x},{cur_y}) to ({nx},{ny})")

        diff = (target_heading - cur_heading) % 4
        if diff == 1:
            actions.append('R')
            cur_heading = target_heading
            poses.append((cur_x, cur_y, cur_heading))
        elif diff == 2:
            actions.append('U')
            cur_heading = target_heading
            poses.append((cur_x, cur_y, cur_heading))
        elif diff == 3:
            actions.append('L')
            cur_heading = target_heading
            poses.append((cur_x, cur_y, cur_heading))

        actions.append('N')
        cur_x, cur_y = nx, ny
        poses.append((cur_x, cur_y, cur_heading))

    return actions, poses


def localize_and_verify(maze: MazeGrid, planned_path, current_idx, dL, dC, dR, heading, wall_threshold=28):
    """
    Compares real sensor readings (dL, dC, dR) with expected walls along the planned path.
    If a discrepancy is detected (e.g. car overshot or undershot a cell), identifies
    the correct cell that matches the physical signature and corrects position.
    
    Returns:
        (corrected_x, corrected_y, corrected_path_idx, was_corrected: bool,
         confidence: str, reason: str)
        
        confidence is one of:
          "high"     - correction backed by a unique wall signature (at least one wall detected)
          "low"      - corridor ambiguity (all-open or all-walled, cannot distinguish cells)
          "verified" - signature matches assumed position, no correction needed
          "mismatch" - signature doesn't match anything on the route
    """
    if not planned_path or current_idx >= len(planned_path):
        return None, None, current_idx, False, "mismatch", "No active path"

    assumed_pos = planned_path[current_idx]
    actual_sig = (dL < wall_threshold, dC < wall_threshold, dR < wall_threshold)
    expected_sig = maze.get_expected_percept(assumed_pos[0], assumed_pos[1], heading)

    if actual_sig == expected_sig:
        return assumed_pos[0], assumed_pos[1], current_idx, False, "verified", "Signature verified"

    # Mismatch detected: search neighboring candidate cells along the planned route
    candidates = []
    if current_idx + 1 < len(planned_path):
        candidates.append((current_idx + 1, planned_path[current_idx + 1], "Overshot cell"))
    if current_idx - 1 >= 0:
        candidates.append((current_idx - 1, planned_path[current_idx - 1], "Undershot cell"))

    for c_idx, cand_pos, label in candidates:
        cand_sig = maze.get_expected_percept(cand_pos[0], cand_pos[1], heading)
        if cand_sig == actual_sig:
            # Determine confidence: high only if the signature has discriminating features
            walls_detected = sum(actual_sig)
            if walls_detected == 0:
                # All open — identical corridor signature, cannot reliably distinguish cells
                confidence = "low"
            elif walls_detected == 3:
                # All walled — boxed in, also potentially ambiguous
                confidence = "low"
            else:
                # Mixed signature (1 or 2 walls) — unique enough for confident correction
                confidence = "high"

            reason = (f"{label}! Expected {assumed_pos} signature {expected_sig}, "
                      f"but actual sensor signature {actual_sig} matches {cand_pos} "
                      f"(confidence: {confidence}).")
            return cand_pos[0], cand_pos[1], c_idx, True, confidence, reason

    return (assumed_pos[0], assumed_pos[1], current_idx, False, "mismatch",
            f"Signature mismatch (expected {expected_sig}, got {actual_sig})")
