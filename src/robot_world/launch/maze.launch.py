import os
import random
import math

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# ============================================================
# Maze parameters
# ============================================================

ROWS = 9
COLS = 9

CELL_SIZE = 3.0

# ------------------------------------------------------------
# Start is ALWAYS the center of the maze
# ------------------------------------------------------------

START = (
    ROWS // 2,
    COLS // 2
)

# ------------------------------------------------------------
# Select the goal corner
#
# Options:
#
# "NW" = top-left
# "NE" = top-right
# "SW" = bottom-left
# "SE" = bottom-right
# ------------------------------------------------------------

GOAL_CORNER = "NE"

random.seed(42)


# ============================================================
# Calculate goal cell
# ============================================================

def get_goal(rows, cols):

    corners = {
        "NW": (rows - 1, 0),
        "NE": (rows - 1, cols - 1),
        "SW": (0, 0),
        "SE": (0, cols - 1)
    }

    if GOAL_CORNER not in corners:
        raise ValueError(
            f"Invalid GOAL_CORNER: {GOAL_CORNER}"
        )

    return corners[GOAL_CORNER]


# ============================================================
# Generate maze
# ============================================================

def generate_maze(rows, cols):

    # Every cell initially has four walls
    #
    # N = North
    # S = South
    # E = East
    # W = West

    walls = {
        (r, c): {
            "N": True,
            "S": True,
            "E": True,
            "W": True
        }
        for r in range(rows)
        for c in range(cols)
    }

    visited = set()

    def get_neighbors(r, c):

        neighbors = []

        if r > 0:
            neighbors.append(
                (r - 1, c, "S", "N")
            )

        if r < rows - 1:
            neighbors.append(
                (r + 1, c, "N", "S")
            )

        if c > 0:
            neighbors.append(
                (r, c - 1, "W", "E")
            )

        if c < cols - 1:
            neighbors.append(
                (r, c + 1, "E", "W")
            )

        return neighbors

    def carve(r, c):

        visited.add((r, c))

        neighbors = get_neighbors(r, c)

        random.shuffle(neighbors)

        for nr, nc, wall, opposite_wall in neighbors:

            if (nr, nc) not in visited:

                # Remove wall between current cell
                # and neighboring cell

                walls[(r, c)][wall] = False
                walls[(nr, nc)][opposite_wall] = False

                carve(nr, nc)

    # Start generating from center
    carve(*START)

    return walls


# ============================================================
# Convert cell coordinates to Gazebo coordinates
# ============================================================

def cell_to_world(row, col, rows, cols):

    # Center of maze is (0, 0)

    x = (
        col - cols // 2
    ) * CELL_SIZE

    y = (
        row - rows // 2
    ) * CELL_SIZE

    return x, y


# ============================================================
# Convert maze walls into Gazebo wall positions
# ============================================================

def maze_to_wall_positions(
    walls,
    rows,
    cols,
    start,
    goal
):

    wall_positions = []

    half_width = cols * CELL_SIZE / 2
    half_height = rows * CELL_SIZE / 2

    # ========================================================
    # Internal walls
    # ========================================================

    for r in range(rows):

        for c in range(cols):

            x, y = cell_to_world(
                r,
                c,
                rows,
                cols
            )

            cell_walls = walls[(r, c)]

            # ------------------------------------------------
            # North wall
            # ------------------------------------------------

            if cell_walls["N"]:

                wall_x = x
                wall_y = y + CELL_SIZE / 2

                wall_positions.append(
                    (
                        wall_x,
                        wall_y,
                        0.5,
                        0.0
                    )
                )

            # ------------------------------------------------
            # West wall
            # ------------------------------------------------

            if cell_walls["W"]:

                wall_x = x - CELL_SIZE / 2
                wall_y = y

                wall_positions.append(
                    (
                        wall_x,
                        wall_y,
                        0.5,
                        math.pi / 2
                    )
                )

    # ========================================================
    # Outer boundary
    # ========================================================

    # --------------------------------------------------------
    # South boundary
    # --------------------------------------------------------

    for c in range(cols):

        if goal == (0, c):
            continue

        x = (
            c - cols // 2
        ) * CELL_SIZE

        y = -half_height

        wall_positions.append(
            (
                x,
                y,
                0.5,
                0.0
            )
        )

    # --------------------------------------------------------
    # North boundary
    # --------------------------------------------------------

    for c in range(cols):

        if goal == (rows - 1, c):
            continue

        x = (
            c - cols // 2
        ) * CELL_SIZE

        y = half_height

        wall_positions.append(
            (
                x,
                y,
                0.5,
                0.0
            )
        )

    # --------------------------------------------------------
    # West boundary
    # --------------------------------------------------------

    for r in range(rows):

        if goal == (r, 0):
            continue

        x = -half_width

        y = (
            r - rows // 2
        ) * CELL_SIZE

        wall_positions.append(
            (
                x,
                y,
                0.5,
                math.pi / 2
            )
        )

    # --------------------------------------------------------
    # East boundary
    # --------------------------------------------------------

    for r in range(rows):

        if goal == (r, cols - 1):
            continue

        x = half_width

        y = (
            r - rows // 2
        ) * CELL_SIZE

        wall_positions.append(
            (
                x,
                y,
                0.5,
                math.pi / 2
            )
        )

    return wall_positions


# ============================================================
# ROS 2 Launch
# ============================================================

def generate_launch_description():

    pkg_world = get_package_share_directory(
        "robot_world"
    )

    models_path = os.path.join(
        pkg_world,
        "models"
    )

    wall_model = os.path.join(
        models_path,
        "wall",
        "model.sdf"
    )

    # --------------------------------------------------------
    # Calculate start and goal
    # --------------------------------------------------------

    start = START

    goal = get_goal(
        ROWS,
        COLS
    )

    print()
    print("======================================")
    print("           MAZE CONFIGURATION")
    print("======================================")
    print(f"Maze size:       {ROWS} x {COLS}")
    print(f"Cell size:       {CELL_SIZE} m")
    print(f"Start cell:      {start}")
    print(f"Goal cell:       {goal}")
    print(f"Goal corner:     {GOAL_CORNER}")
    print("======================================")
    print()

    # --------------------------------------------------------
    # Generate maze
    # --------------------------------------------------------

    walls = generate_maze(
        ROWS,
        COLS
    )

    # --------------------------------------------------------
    # Convert maze to Gazebo wall positions
    # --------------------------------------------------------

    wall_positions = maze_to_wall_positions(
        walls,
        ROWS,
        COLS,
        start,
        goal
    )

    # --------------------------------------------------------
    # Spawn walls
    # --------------------------------------------------------

    wall_spawns = []

    for i, (x, y, z, yaw) in enumerate(
        wall_positions
    ):

        wall_spawns.append(
            Node(
                package="ros_gz_sim",
                executable="create",

                arguments=[
                    "-name",
                    f"wall_{i}",

                    "-file",
                    wall_model,

                    "-x",
                    str(x),

                    "-y",
                    str(y),

                    "-z",
                    str(z),

                    "-Y",
                    str(yaw)
                ],

                output="screen"
            )
        )

    return LaunchDescription(
        wall_spawns
    )