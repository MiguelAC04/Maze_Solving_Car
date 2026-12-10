import argparse
import json
import os
import sys
import time

try:
    from .maze_planner import (
        MazeGrid, solve_bfs, solve_dfs, solve_astar, build_orders, orders_summary,
        NORTH, EAST, SOUTH, WEST, HEADING_NAMES
    )
    from .car_client import CarBluetoothClient
    from .maze_gui import MazeApp
except ImportError:
    from maze_planner import (
        MazeGrid, solve_bfs, solve_dfs, solve_astar, build_orders, orders_summary,
        NORTH, EAST, SOUTH, WEST, HEADING_NAMES
    )
    from car_client import CarBluetoothClient
    from maze_gui import MazeApp


def run_cli(args):
    print("=" * 60)
    print("Maze Solving Car - Headless Mission Runner")
    print("=" * 60)

    # 1. Load Maze
    if not os.path.exists(args.preset):
        print(f"[!] Preset file not found: {args.preset}")
        sys.exit(1)

    with open(args.preset, "r") as f:
        data = json.load(f)

    grid = MazeGrid.from_dict(data["maze"])
    start = tuple(data.get("start", (0, 0)))
    goal = tuple(data.get("goal", (3, 3)))
    heading_str = data.get("heading", "NORTH")
    heading = HEADING_NAMES.index(heading_str) if heading_str in HEADING_NAMES else NORTH

    print(f"[*] Maze loaded: {args.preset}")
    print(f"[*] Start: {start} | Goal: {goal} | Heading: {heading_str}")

    # 2. Plan Path
    algo = args.algo.lower()
    if algo == "bfs":
        path = solve_bfs(grid, start, goal)
        name = "BFS"
    elif algo == "dfs":
        path = solve_dfs(grid, start, goal)
        name = "DFS"
    else:
        path = solve_astar(grid, start, goal)
        name = "A* (Manhattan)"

    if not path:
        print(f"[!] {name} could not find a path to the goal!")
        sys.exit(1)

    orders = build_orders(grid, path, heading)
    print(f"[+] {name} Path found ({len(path)} cells): {path}")
    print(f"[+] Orders ({len(orders)}): {orders_summary(orders)}")
    for order in orders:
        print(f"      {order.to_line()}")

    if args.dry_run:
        print("[*] Dry-run complete. Exiting without robot connection.")
        return

    # 3. Connect and Execute
    client = CarBluetoothClient()
    if not client.connect(port=args.port):
        print("[!] Connection failed.")
        sys.exit(1)

    print("\n[*] Starting execution...")
    try:
        completed = True
        for i, order in enumerate(orders):
            print(f"--> Order {i + 1}/{len(orders)}: {order.to_line()}")
            ok, dL, dC, dR = client.send_order_and_wait(order)
            if not ok:
                print(f"[!] Order {i + 1} failed or timed out. Aborting.")
                completed = False
                break
            time.sleep(0.4)
        if completed:
            print("\n[🎉] Mission completed successfully!")
    except KeyboardInterrupt:
        print("\n[!] Interrupted by user.")
    finally:
        client.disconnect()


def main():
    parser = argparse.ArgumentParser(description="Maze Solving Car - AI Navigation Control")
    parser.add_argument("--cli", action="store_true", help="Run in headless CLI mode instead of GUI")
    parser.add_argument("--preset", type=str, default=os.path.join(os.path.dirname(__file__), "presets", "simple_s_curve.json"),
                        help="Path to maze preset JSON")
    parser.add_argument("--algo", type=str, default="astar", choices=["bfs", "dfs", "astar"],
                        help="Path planning algorithm (default: astar)")
    parser.add_argument("--port", type=str, default=None, help="COM port for Bluetooth HC-06")
    parser.add_argument("--dry-run", action="store_true", help="Compute path without sending commands to car")

    args = parser.parse_args()

    if args.cli:
        run_cli(args)
    else:
        app = MazeApp()
        app.mainloop()


if __name__ == "__main__":
    main()
