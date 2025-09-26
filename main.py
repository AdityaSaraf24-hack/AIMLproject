import heapq
import math
import argparse
import time
import copy

# --- UPDATED FUNCTION ---
def load_grid_from_file(filepath):
    """
    Loads a grid map from a text file and validates that it's rectangular.
    """
    grid = []
    start_pos = None
    goal_pos = None
    with open(filepath, 'r') as f:
        # Read all lines first to process them
        lines = f.readlines()

    # Get the expected number of columns from the first line
    if not lines:
        raise ValueError("Map file is empty.")
    
    expected_cols = len(lines[0].strip().split())

    for r, line in enumerate(lines):
        row = []
        elements = line.strip().split()

        # --- VALIDATION CHECK ---
        if len(elements) != expected_cols:
            raise ValueError(f"Map file is not rectangular! Row {r} has {len(elements)} columns, but expected {expected_cols}.")

        for c, char in enumerate(elements):
            if char == 'S':
                start_pos = (r, c)
                row.append(1)
            elif char == 'G':
                goal_pos = (r, c)
                row.append(1)
            elif char == 'X':
                row.append(-1)
            else:
                row.append(int(char))
        grid.append(row)
        
    if not start_pos or not goal_pos:
        raise ValueError("Map must have a 'S'tart and 'G'oal.")
    return grid, start_pos, goal_pos

def get_neighbors(grid, position):
    """Finds valid neighbors for a given position."""
    neighbors, (row, col) = [], position
    num_rows, num_cols = len(grid), len(grid[0])
    moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    for dr, dc in moves:
        new_row, new_col = row + dr, col + dc
        if 0 <= new_row < num_rows and 0 <= new_col < num_cols and grid[new_row][new_col] != -1:
            neighbors.append((new_row, new_col))
    return neighbors

def heuristic(a, b):
    """Calculates the Manhattan distance."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def reconstruct_path(came_from, current):
    """Reconstructs the path from the goal back to the start."""
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.insert(0, current)
    return path

def a_star_search(grid, start, goal):
    """Finds the lowest cost path using A* search."""
    open_set = [(0, start)]
    came_from = {}
    g_score = { (r, c): float('inf') for r in range(len(grid)) for c in range(len(grid[0])) }
    g_score[start] = 0
    f_score = { (r, c): float('inf') for r in range(len(grid)) for c in range(len(grid[0])) }
    f_score[start] = heuristic(start, goal)
    nodes_expanded = 0
    while open_set:
        nodes_expanded += 1
        current = heapq.heappop(open_set)[1]
        if current == goal:
            path = reconstruct_path(came_from, current)
            return path, g_score[goal], nodes_expanded
        for neighbor in get_neighbors(grid, current):
            movement_cost = grid[neighbor[0]][neighbor[1]]
            tentative_g_score = g_score[current] + movement_cost
            if tentative_g_score < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = tentative_g_score + heuristic(neighbor, goal)
                if (f_score[neighbor], neighbor) not in open_set:
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
    return None, float('inf'), nodes_expanded

def simulate_replanning(grid, start, goal):
    """Demonstrates the agent's ability to replan."""
    print("--- Initial Plan ---")
    initial_path, _, _ = a_star_search(grid, start, goal)
    if not initial_path:
        print("No initial path found. Cannot run simulation.")
        return
    print(f"Initial path found: {initial_path}")
    steps_to_move = 3
    if len(initial_path) <= steps_to_move + 1:
        print("Path is too short to simulate an obstacle. Try a larger map.")
        return
    current_position = initial_path[steps_to_move]
    obstacle_position = initial_path[steps_to_move + 1]
    print(f"\nAgent moves {steps_to_move} steps to {current_position}.")
    print(f"!!! A dynamic obstacle suddenly appears at {obstacle_position} blocking the path!")
    new_grid = copy.deepcopy(grid)
    new_grid[obstacle_position[0]][obstacle_position[1]] = -1
    print("\n--- Replanning ---")
    print(f"Agent is now at {current_position}. Finding a new path to {goal}...")
    new_path, new_cost, new_nodes = a_star_search(new_grid, current_position, goal)
    if new_path:
        print("\n--- New Plan Found ---")
        print(f"Replanned path: {new_path}")
        full_path = initial_path[:steps_to_move+1] + new_path[1:]
        print(f"Full journey: {full_path}")
    else:
        print("Agent could not find a new path after the obstacle appeared.")

def main():
    parser = argparse.ArgumentParser(description="Run A* pathfinding agent.")
    parser.add_argument("map_file", help="Path to the map file.")
    parser.add_argument("--simulate", action="store_true", help="Run the dynamic replanning simulation.")
    args = parser.parse_args()
    try:
        grid, start, goal = load_grid_from_file(args.map_file)
        if args.simulate:
            print(f"--- Running Dynamic Replanning Simulation on {args.map_file} ---")
            simulate_replanning(grid, start, goal)
        else:
            print(f"--- Running Standard A* Search on {args.map_file} ---")
            start_time = time.time()
            path, cost, nodes_expanded = a_star_search(grid, start, goal)
            end_time = time.time()
            execution_time = (end_time - start_time) * 1000
            if path:
                print("\n--- Results ---")
                print(f"Path found: {path}")
                print(f"Total Cost: {cost}")
                print(f"Nodes Expanded: {nodes_expanded}")
                print(f"Execution Time: {execution_time:.2f} ms")
            else:
                print("No path could be found.")
    except (FileNotFoundError, ValueError) as e:
        print(f"\n--- ERROR ---")
        print(f"An error occurred: {e}")
        print("Please check your map file and try again.")

if __name__ == "__main__":
    main()