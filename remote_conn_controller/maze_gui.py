import json
import os
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

try:
    from .maze_planner import (
        MazeGrid, solve_bfs, solve_dfs, solve_astar, path_to_actions, localize_and_verify,
        NORTH, EAST, SOUTH, WEST, HEADING_NAMES, HEADING_SYMBOLS
    )
    from .car_client import CarBluetoothClient, find_outgoing_bluetooth_ports
except ImportError:
    from maze_planner import (
        MazeGrid, solve_bfs, solve_dfs, solve_astar, path_to_actions, localize_and_verify,
        NORTH, EAST, SOUTH, WEST, HEADING_NAMES, HEADING_SYMBOLS
    )
    from car_client import CarBluetoothClient, find_outgoing_bluetooth_ports

# Manual driving keys -> firmware bytes ('A'/'D' spin continuously; 'L'/'R' are 90-degree RPC turns)
MANUAL_KEYS = {'w': 'F', 's': 'B', 'a': 'A', 'd': 'D', 'q': 'G', 'e': 'I'}

CELL_SIZE = 95
MARGIN = 40
GRID_DIM = 4


class MazeApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Maze Solving Car - AI Mission Control & Manual Driving")
        self.geometry("1060x700")
        self.minsize(980, 640)
        self.configure(bg="#f8fafc")

        # Core State
        self.maze = MazeGrid(GRID_DIM, GRID_DIM)
        self.start_pos = (0, 0)
        self.goal_pos = (3, 3)
        self.car_pos = (0, 0)
        self.car_heading = NORTH

        self.click_mode = tk.StringVar(value="wall")
        self.algo_var = tk.StringVar(value="astar")
        self.heading_var = tk.StringVar(value="NORTH")
        self.sim_mode = tk.BooleanVar(value=False)
        self.auto_correct_var = tk.BooleanVar(value=True)

        self.planned_path = []
        self.planned_actions = []
        self.planned_poses = []
        self.current_action_idx = 0
        self.is_running = False
        self.is_paused = False
        self.step_delay_var = tk.DoubleVar(value=0.8)
        self._manual_held_key = None
        self._manual_lock = threading.Lock()
        self._manual_sender_running = False
        self._cfg = {'sim': False, 'auto_correct': True, 'delay': 0.8}  # snapshot read by worker threads
        self._worker = None          # thread running the plan or a single step
        self._last_telemetry = None  # (dL, dC, dR, timestamp) of the latest telemetry line

        # Bluetooth Client
        self.client = CarBluetoothClient(
            on_telemetry=self._on_telemetry_received,
            on_log=self._on_client_log
        )

        self._build_ui()
        self._load_default_preset()
        self.draw_grid()

        # Keyboard Bindings
        self.bind("<KeyPress>", self._on_key_press)
        self.bind("<KeyRelease>", self._on_key_release)
        self.bind("<space>", lambda e: self.emergency_stop())
        self.bind("<Escape>", lambda e: self.emergency_stop())

    def _build_ui(self):
        main_frame = ttk.Frame(self, padding=12)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # ---------------- LEFT: Canvas ----------------
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=False, padx=(0, 15))

        canvas_width = MARGIN * 2 + CELL_SIZE * GRID_DIM
        canvas_height = MARGIN * 2 + CELL_SIZE * GRID_DIM
        self.canvas = tk.Canvas(left_frame, width=canvas_width, height=canvas_height,
                                bg="#ffffff", highlightthickness=1, highlightbackground="#cbd5e1")
        self.canvas.pack(side=tk.TOP, pady=(0, 8))
        self.canvas.bind("<Button-1>", self._on_canvas_click)

        legend_frame = ttk.Frame(left_frame)
        legend_frame.pack(fill=tk.X)
        ttk.Label(legend_frame, text="Click internal borders to toggle walls. Click cells to set Start / Goal.",
                  font=("Segoe UI", 9, "italic"), foreground="#64748b").pack()

        # ---------------- RIGHT: Controls & Notebook ----------------
        right_frame = ttk.Frame(main_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # Top Emergency Banner
        top_bar = ttk.Frame(right_frame)
        top_bar.pack(fill=tk.X, pady=(0, 8))

        self.btn_stop = tk.Button(top_bar, text="🛑 EMERGENCY STOP (Space / Esc)",
                                  font=("Segoe UI", 11, "bold"), bg="#dc2626", fg="white",
                                  activebackground="#b91c1c", activeforeground="white",
                                  relief=tk.RAISED, cursor="hand2", command=self.emergency_stop)
        self.btn_stop.pack(fill=tk.X, ipady=4)

        # Live Sensors Status Box
        sensor_box = tk.Frame(right_frame, bg="#0f172a", padx=10, pady=8, highlightbackground="#334155", highlightthickness=1)
        sensor_box.pack(fill=tk.X, pady=(0, 8))

        self.lbl_telemetry = tk.Label(
            sensor_box,
            text="📡 Telemetry: L: -- cm | C: -- cm | R: -- cm  [Waiting for car...]",
            font=("Consolas", 11, "bold"),
            bg="#0f172a",
            fg="#38bdf8"
        )
        self.lbl_telemetry.pack(anchor=tk.W)

        # Notebook Tabs: Autonomous Planner vs Manual Drive
        self.notebook = ttk.Notebook(right_frame)
        self.notebook.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        tab_auto = ttk.Frame(self.notebook, padding=8)
        tab_manual = ttk.Frame(self.notebook, padding=8)

        self.notebook.add(tab_auto, text="🤖 Autonomous Planner (BFS/DFS/A*)")
        self.notebook.add(tab_manual, text="🎮 Manual Driving (WASD)")
        self.notebook.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        # ======= TAB 1: AUTONOMOUS =======
        setup_group = ttk.LabelFrame(tab_auto, text="Maze Setup", padding=8)
        setup_group.pack(fill=tk.X, pady=(0, 6))

        row1 = ttk.Frame(setup_group)
        row1.pack(fill=tk.X, pady=2)
        ttk.Label(row1, text="Tool:").pack(side=tk.LEFT, padx=(0, 6))
        for text, mode in [("Toggle Walls", "wall"), ("Set Start (S)", "start"), ("Set Goal (E)", "goal")]:
            ttk.Radiobutton(row1, text=text, variable=self.click_mode, value=mode).pack(side=tk.LEFT, padx=4)

        row2 = ttk.Frame(setup_group)
        row2.pack(fill=tk.X, pady=(4, 2))
        ttk.Label(row2, text="Initial Heading:").pack(side=tk.LEFT, padx=(0, 6))
        heading_combo = ttk.Combobox(row2, textvariable=self.heading_var, values=HEADING_NAMES, state="readonly", width=8)
        heading_combo.pack(side=tk.LEFT, padx=(0, 10))
        heading_combo.bind("<<ComboboxSelected>>", self._on_heading_changed)

        ttk.Button(row2, text="Clear Walls", command=self._clear_walls).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="Save Preset", command=self._save_preset).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="Load Preset", command=self._load_preset).pack(side=tk.LEFT, padx=2)

        search_group = ttk.LabelFrame(tab_auto, text="Search Algorithm & Optimization", padding=8)
        search_group.pack(fill=tk.X, pady=(0, 6))

        alg_row = ttk.Frame(search_group)
        alg_row.pack(fill=tk.X, pady=2)
        for label, val in [("A* (Manhattan)", "astar"), ("BFS (Optimal)", "bfs"), ("DFS (Tree Stack)", "dfs")]:
            ttk.Radiobutton(alg_row, text=label, variable=self.algo_var, value=val).pack(side=tk.LEFT, padx=6)

        plan_row = ttk.Frame(search_group)
        plan_row.pack(fill=tk.X, pady=(4, 2))
        ttk.Button(plan_row, text="🔍 Calculate Path", command=self.calculate_path).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Checkbutton(plan_row, text="Sensor Self-Correction", variable=self.auto_correct_var).pack(side=tk.LEFT, padx=(0, 8))

        self.lbl_path_info = ttk.Label(search_group, text="Status: Ready to plan", foreground="#0369a1")
        self.lbl_path_info.pack(anchor=tk.W, pady=(4, 0))

        exec_group = ttk.LabelFrame(tab_auto, text="Execution", padding=8)
        exec_group.pack(fill=tk.X, pady=(0, 6))

        conn_row = ttk.Frame(exec_group)
        conn_row.pack(fill=tk.X, pady=2)
        ttk.Label(conn_row, text="Port:").pack(side=tk.LEFT, padx=(0, 4))
        self.port_combo = ttk.Combobox(conn_row, width=8)
        self.port_combo.pack(side=tk.LEFT, padx=(0, 4))
        self._refresh_ports()
        ttk.Button(conn_row, text="🔄", width=3, command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 6))

        self.btn_connect = ttk.Button(conn_row, text="Connect Car", command=self._toggle_connect)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 10))
        ttk.Checkbutton(conn_row, text="Simulate", variable=self.sim_mode).pack(side=tk.LEFT)

        run_row = ttk.Frame(exec_group)
        run_row.pack(fill=tk.X, pady=(6, 2))
        self.btn_run = ttk.Button(run_row, text="🚀 Run Plan", command=self.run_plan)
        self.btn_run.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_pause = ttk.Button(run_row, text="⏸ Pause", command=self.toggle_pause)
        self.btn_pause.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_step = ttk.Button(run_row, text="⏭ Step 1", command=self.step_action)
        self.btn_step.pack(side=tk.LEFT, padx=(0, 4))
        self.btn_reset = ttk.Button(run_row, text="↩ Reset Car to Start", command=self.reset_car)
        self.btn_reset.pack(side=tk.LEFT, padx=(0, 8))

        # Heading trim and step delay controls
        nudge_row = ttk.Frame(exec_group)
        nudge_row.pack(fill=tk.X, pady=(4, 2))
        ttk.Label(nudge_row, text="Trim Heading:").pack(side=tk.LEFT, padx=(0, 2))
        ttk.Button(nudge_row, text="◀ 5° L ([)", width=9, command=lambda: self.trigger_nudge('<')).pack(side=tk.LEFT, padx=1)
        ttk.Button(nudge_row, text="5° R (]) ▶", width=9, command=lambda: self.trigger_nudge('>')).pack(side=tk.LEFT, padx=(1, 8))

        ttk.Label(nudge_row, text="Step Delay:").pack(side=tk.LEFT, padx=(0, 2))
        delay_spin = ttk.Spinbox(nudge_row, from_=0.3, to=5.0, increment=0.2, textvariable=self.step_delay_var, width=5)
        delay_spin.pack(side=tk.LEFT, padx=(0, 2))
        ttk.Label(nudge_row, text="s").pack(side=tk.LEFT)

        # ======= TAB 2: MANUAL DRIVING =======
        man_box = ttk.LabelFrame(tab_manual, text="Manual Keyboard Driving (W A S D)", padding=10)
        man_box.pack(fill=tk.X, pady=6)

        ttk.Label(man_box, text="Focus window and use your keyboard:\n"
                                " • W / S: Drive Forward / Reverse\n"
                                " • A / D: Spin Left / Right in place\n"
                                " • Q / E: Curve Forward-Left / Right\n"
                                " • [ / ]: Trim 5° Left / Right\n"
                                " • Space / Esc: Brake / Stop\n"
                                " • Keys 1 - 9: Set motor speed level",
                  font=("Consolas", 9)).pack(anchor=tk.W, pady=(0, 10))

        grid_btn_frame = ttk.Frame(man_box)
        grid_btn_frame.pack(anchor=tk.CENTER)

        ttk.Button(grid_btn_frame, text="Q (Curve L)", width=10, command=lambda: self._send_manual('G')).grid(row=0, column=0, padx=2, pady=2)
        ttk.Button(grid_btn_frame, text="W (Forward)", width=12, command=lambda: self._send_manual('F')).grid(row=0, column=1, padx=2, pady=2)
        ttk.Button(grid_btn_frame, text="E (Curve R)", width=10, command=lambda: self._send_manual('I')).grid(row=0, column=2, padx=2, pady=2)

        ttk.Button(grid_btn_frame, text="A (Spin L)", width=10, command=lambda: self._send_manual('A')).grid(row=1, column=0, padx=2, pady=2)
        ttk.Button(grid_btn_frame, text="SPACE (STOP)", width=12, command=self.emergency_stop).grid(row=1, column=1, padx=2, pady=2)
        ttk.Button(grid_btn_frame, text="D (Spin R)", width=10, command=lambda: self._send_manual('D')).grid(row=1, column=2, padx=2, pady=2)

        ttk.Button(grid_btn_frame, text="S (Reverse)", width=12, command=lambda: self._send_manual('B')).grid(row=2, column=1, padx=2, pady=2)

        nudge_man_frame = ttk.Frame(man_box)
        nudge_man_frame.pack(anchor=tk.CENTER, pady=(6, 0))
        ttk.Button(nudge_man_frame, text="◀ Nudge 5° Left ([)", width=18, command=lambda: self.trigger_nudge('<')).pack(side=tk.LEFT, padx=3)
        ttk.Button(nudge_man_frame, text="Nudge 5° Right (]) ▶", width=18, command=lambda: self.trigger_nudge('>')).pack(side=tk.LEFT, padx=3)

        spd_frame = ttk.Frame(man_box)
        spd_frame.pack(anchor=tk.CENTER, pady=(10, 0))
        ttk.Label(spd_frame, text="Speed Level:").pack(side=tk.LEFT, padx=(0, 5))
        for spd in range(1, 10):
            ttk.Button(spd_frame, text=str(spd), width=2,
                       command=lambda s=spd: self._send_manual(str(s))).pack(side=tk.LEFT, padx=1)

        # Mission Logs Box
        log_group = ttk.LabelFrame(right_frame, text="Mission Logs", padding=6)
        log_group.pack(fill=tk.BOTH, expand=True)

        self.txt_log = tk.Text(log_group, height=6, bg="#0f172a", fg="#f1f5f9",
                               font=("Consolas", 9), insertbackground="white")
        self.txt_log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll = ttk.Scrollbar(log_group, command=self.txt_log.yview)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.txt_log.config(yscrollcommand=scroll.set)

    # ---------------- TAB SWITCH ----------------
    def _on_tab_changed(self, event=None):
        selected_tab = self.notebook.tab(self.notebook.select(), "text")
        if "Manual" in selected_tab and self._busy():
            self.notebook.select(0)
            self.log("[!] Stop the running plan before switching to manual driving.")
            return
        if "Manual" in selected_tab:
            # Tell car to switch to MANUAL mode
            if self.client.is_connected():
                self.client.send_manual_cmd('M')
                self.log("[MODE] Switched car to MANUAL mode.")

    # ---------------- DEFAULT PRESET ----------------
    def _load_default_preset(self):
        preset_path = os.path.join(os.path.dirname(__file__), "presets", "spiral_user_maze.json")
        if os.path.exists(preset_path):
            try:
                with open(preset_path, "r") as f:
                    data = json.load(f)
                self.maze = MazeGrid.from_dict(data["maze"])
                self.start_pos = tuple(data.get("start", (0, 0)))
                self.goal_pos = tuple(data.get("goal", (3, 3)))
                self.car_pos = self.start_pos
                self.heading_var.set(data.get("heading", "NORTH"))
                self._on_heading_changed()
                self.calculate_path()
            except Exception:
                pass

    # ---------------- CANVAS & GRID RENDERING ----------------
    def _to_canvas(self, x, y):
        cx = MARGIN + x * CELL_SIZE
        cy = MARGIN + (GRID_DIM - 1 - y) * CELL_SIZE
        return cx, cy

    def _to_grid(self, cx, cy):
        gx = (cx - MARGIN) // CELL_SIZE
        gy = GRID_DIM - 1 - ((cy - MARGIN) // CELL_SIZE)
        if 0 <= gx < GRID_DIM and 0 <= gy < GRID_DIM:
            return int(gx), int(gy)
        return None, None

    def draw_grid(self):
        self.canvas.delete("all")

        # Cells
        for x in range(GRID_DIM):
            for y in range(GRID_DIM):
                cx, cy = self._to_canvas(x, y)
                fill_color = "#f8fafc"
                if (x, y) == self.start_pos:
                    fill_color = "#dcfce7"
                elif (x, y) == self.goal_pos:
                    fill_color = "#fee2e2"

                self.canvas.create_rectangle(cx, cy, cx + CELL_SIZE, cy + CELL_SIZE,
                                             fill=fill_color, outline="#e2e8f0", width=1)
                self.canvas.create_text(cx + 14, cy + 12, text=f"({x},{y})",
                                        font=("Segoe UI", 7), fill="#94a3b8")

        # Planned Path overlay
        if self.planned_path and len(self.planned_path) > 1:
            for i in range(len(self.planned_path) - 1):
                p1 = self.planned_path[i]
                p2 = self.planned_path[i + 1]
                c1x, c1y = self._to_canvas(p1[0], p1[1])
                c2x, c2y = self._to_canvas(p2[0], p2[1])
                mid1 = (c1x + CELL_SIZE // 2, c1y + CELL_SIZE // 2)
                mid2 = (c2x + CELL_SIZE // 2, c2y + CELL_SIZE // 2)
                self.canvas.create_line(mid1[0], mid1[1], mid2[0], mid2[1],
                                        fill="#f59e0b", width=5, capstyle=tk.ROUND)
                self.canvas.create_oval(mid1[0] - 4, mid1[1] - 4, mid1[0] + 4, mid1[1] + 4,
                                        fill="#d97706", outline="")

        # Start and Goal Badges
        sx, sy = self._to_canvas(self.start_pos[0], self.start_pos[1])
        self.canvas.create_text(sx + CELL_SIZE // 2, sy + CELL_SIZE // 2,
                                text="S", font=("Segoe UI", 16, "bold"), fill="#16a34a")

        gx, gy = self._to_canvas(self.goal_pos[0], self.goal_pos[1])
        self.canvas.create_text(gx + CELL_SIZE // 2, gy + CELL_SIZE // 2,
                                text="E", font=("Segoe UI", 16, "bold"), fill="#dc2626")

        # Car Icon
        car_cx, car_cy = self._to_canvas(self.car_pos[0], self.car_pos[1])
        symbol = HEADING_SYMBOLS[self.car_heading]
        self.canvas.create_oval(car_cx + CELL_SIZE // 2 - 16, car_cy + CELL_SIZE // 2 - 16,
                                car_cx + CELL_SIZE // 2 + 16, car_cy + CELL_SIZE // 2 + 16,
                                fill="#2563eb", outline="#1d4ed8", width=2)
        self.canvas.create_text(car_cx + CELL_SIZE // 2, car_cy + CELL_SIZE // 2,
                                text=symbol, font=("Segoe UI", 14, "bold"), fill="white")

        # Internal Walls
        wall_color_solid = "#0f172a"
        wall_color_open = "#e2e8f0"

        for x in range(GRID_DIM):
            for y in range(GRID_DIM - 1):
                cx, cy = self._to_canvas(x, y)
                is_wall = self.maze.h_walls[x][y]
                color = wall_color_solid if is_wall else wall_color_open
                width = 6 if is_wall else 2
                dash = () if is_wall else (3, 3)
                self.canvas.create_line(cx, cy, cx + CELL_SIZE, cy,
                                        fill=color, width=width, dash=dash, capstyle=tk.ROUND)

        for x in range(GRID_DIM - 1):
            for y in range(GRID_DIM):
                cx, cy = self._to_canvas(x, y)
                line_x = cx + CELL_SIZE
                is_wall = self.maze.v_walls[x][y]
                color = wall_color_solid if is_wall else wall_color_open
                width = 6 if is_wall else 2
                dash = () if is_wall else (3, 3)
                self.canvas.create_line(line_x, cy, line_x, cy + CELL_SIZE,
                                        fill=color, width=width, dash=dash, capstyle=tk.ROUND)

        # Outer Boundaries
        top_left = self._to_canvas(0, 3)
        bot_right = self._to_canvas(3, 0)
        self.canvas.create_rectangle(top_left[0], top_left[1],
                                     bot_right[0] + CELL_SIZE, bot_right[1] + CELL_SIZE,
                                     outline=wall_color_solid, width=6)

    # ---------------- INTERACTION ----------------
    def _on_canvas_click(self, event):
        if self._busy():
            self.log("[!] Maze editing is locked while a plan is running.")
            return
        mx, my = event.x, event.y
        mode = self.click_mode.get()

        if mode == "start":
            gx, gy = self._to_grid(mx, my)
            if gx is not None and (gx, gy) != self.goal_pos:
                self.start_pos = (gx, gy)
                self.car_pos = (gx, gy)
                self.calculate_path()
                self.draw_grid()
            return

        if mode == "goal":
            gx, gy = self._to_grid(mx, my)
            if gx is not None and (gx, gy) != self.start_pos:
                self.goal_pos = (gx, gy)
                self.calculate_path()
                self.draw_grid()
            return

        best_dist = 18.0
        best_wall = None

        for x in range(GRID_DIM):
            for y in range(GRID_DIM - 1):
                cx, cy = self._to_canvas(x, y)
                if cx <= mx <= cx + CELL_SIZE and abs(my - cy) < best_dist:
                    best_dist = abs(my - cy)
                    best_wall = ('h', x, y)

        for x in range(GRID_DIM - 1):
            for y in range(GRID_DIM):
                cx, cy = self._to_canvas(x, y)
                line_x = cx + CELL_SIZE
                if cy <= my <= cy + CELL_SIZE and abs(mx - line_x) < best_dist:
                    best_dist = abs(mx - line_x)
                    best_wall = ('v', x, y)

        if best_wall:
            wtype, wx, wy = best_wall
            if wtype == 'h':
                self.maze.h_walls[wx][wy] = not self.maze.h_walls[wx][wy]
            else:
                self.maze.v_walls[wx][wy] = not self.maze.v_walls[wx][wy]
            self.calculate_path()
            self.draw_grid()

    def _on_heading_changed(self, event=None):
        if self._busy():
            return
        h_str = self.heading_var.get()
        if h_str in HEADING_NAMES:
            self.car_heading = HEADING_NAMES.index(h_str)
            self.calculate_path()
            self.draw_grid()

    def _clear_walls(self):
        if self._busy():
            self.log("[!] Maze editing is locked while a plan is running.")
            return
        self.maze = MazeGrid(GRID_DIM, GRID_DIM)
        self.calculate_path()
        self.draw_grid()
        self.log("Cleared all internal maze walls.")

    # ---------------- MANUAL KEYBOARD DRIVING ----------------
    def _on_key_press(self, event):
        if not event.char or self._typing_in_field():
            return
        k = event.char.lower()
        if k in ('[', '<'):
            self.trigger_nudge('<')       # heading trim also works while a plan is paused
        elif k in (']', '>'):
            self.trigger_nudge('>')
        elif not self._manual_tab_active() or self._busy():
            return                        # driving and speed keys only act on the Manual tab
        elif k in MANUAL_KEYS:
            with self._manual_lock:
                self._manual_held_key = MANUAL_KEYS[k]
                if not self._manual_sender_running:
                    self._manual_sender_running = True
                    threading.Thread(target=self._manual_held_sender, daemon=True).start()
        elif k in '123456789':
            self._send_manual(k)

    def _on_key_release(self, event):
        k = (event.char or "").lower()
        if k in MANUAL_KEYS:
            with self._manual_lock:
                if self._manual_held_key == MANUAL_KEYS[k]:   # releasing another key must not stop this one
                    self._manual_held_key = None

    def _manual_held_sender(self):
        """Resends the held manual key to satisfy the firmware's 400 ms watchdog, then stops the car."""
        while True:
            with self._manual_lock:
                key = self._manual_held_key
                if key is None:
                    self._manual_sender_running = False
                    break
            self.client.send_manual_cmd(key)
            time.sleep(0.08)
        self.client.send_manual_cmd(' ')

    def _send_manual(self, cmd_char):
        if cmd_char == ' ':
            self.client.send_manual_cmd(' ')
            return
        if self.client.is_connected():
            self.client.send_manual_cmd(cmd_char)

    # ---------------- PLANNING ----------------
    def _solve(self, start, goal):
        """Runs the selected search algorithm. Returns (path or None, display name)."""
        algo = self.algo_var.get()
        if algo == "bfs":
            return solve_bfs(self.maze, start, goal), "BFS (Breadth-First)"
        if algo == "dfs":
            return solve_dfs(self.maze, start, goal), "DFS (Depth-First)"
        return solve_astar(self.maze, start, goal), "A* (Manhattan Distance)"

    def calculate_path(self):
        """Plans from the car's believed pose (position and heading), not from the original start."""
        if self._busy():
            self.log("[!] Cannot replan while a plan is running.")
            return
        path, name = self._solve(self.car_pos, self.goal_pos)

        self.planned_path = path or []
        if path:
            actions, poses = path_to_actions(path, self.car_heading)
            self.planned_actions = actions
            self.planned_poses = poses
            self.current_action_idx = 0
            self.lbl_path_info.config(
                text=f"{name}: {len(path)} cells, {len(actions)} actions -> {' '.join(actions)}",
                foreground="#047857"
            )
            self.log(f"[Planner] {name} path ({len(path)} cells): {path}")
            self.log(f"[Planner] Action sequence ({len(actions)} steps): {actions}")
        else:
            self.planned_actions = []
            self.planned_poses = []
            self.lbl_path_info.config(text=f"{name}: NO PATH FOUND (Blocked by walls)", foreground="#dc2626")
            self.log(f"[Planner] {name}: No path found from {self.car_pos} to {self.goal_pos}!")

        self.draw_grid()

    # ---------------- AUTONOMOUS EXECUTION & LOCALIZATION ----------------
    def _snapshot_cfg(self):
        """Copies the Tk-variable settings into plain values. Worker threads read this instead of
        touching Tk variables, which are not thread-safe."""
        self._cfg = {
            'sim': self.sim_mode.get(),
            'auto_correct': self.auto_correct_var.get(),
            'delay': self.step_delay_var.get(),
        }

    def _busy(self):
        return self.is_running or self._worker_alive()

    def _manual_tab_active(self):
        return self.notebook.index(self.notebook.select()) == 1

    def _typing_in_field(self):
        try:
            w = self.focus_get()
        except KeyError:   # Tk raises this for transient popdown widgets
            return False
        if isinstance(w, ttk.Combobox):
            return str(w.cget("state")) != "readonly"   # read-only combos accept no typing
        return isinstance(w, (tk.Entry, ttk.Entry, ttk.Spinbox, tk.Text))

    def reset_car(self):
        """Puts the believed pose back at the start cell with the selected heading and replans."""
        if self._busy():
            self.log("[!] Cannot reset while a plan is running. Press stop first.")
            return
        self.car_pos = self.start_pos
        h_str = self.heading_var.get()
        self.car_heading = HEADING_NAMES.index(h_str) if h_str in HEADING_NAMES else NORTH
        self.calculate_path()
        self.log(f"[RESET] Car pose reset to {self.car_pos} facing {HEADING_NAMES[self.car_heading]}. "
                 f"Place the car there before running.")

    def _worker_alive(self):
        return self._worker is not None and self._worker.is_alive()

    def run_plan(self):
        if self.is_running or self._worker_alive():
            return
        if not self.planned_actions or self.current_action_idx >= len(self.planned_actions):
            self.calculate_path()
            if not self.planned_actions:
                messagebox.showwarning("Nothing to execute",
                                       "No path from the car's current cell, or it is already at the goal.\n"
                                       "Use 'Reset Car to Start' to run the plan again.")
                return

        self._snapshot_cfg()
        self.is_running = True
        self.btn_run.config(state=tk.DISABLED)
        self._worker = threading.Thread(target=self._run_worker, daemon=True)
        self._worker.start()

    def _run_worker(self):
        self.log("[*] Starting autonomous route execution...")
        while self.is_running and self.current_action_idx < len(self.planned_actions):
            idx = self.current_action_idx
            action = self.planned_actions[idx]
            self.log(f"[EXEC] Step {idx + 1}/{len(self.planned_actions)}: Action '{action}'")

            ok, dL, dC, dR = self._execute_action(action, sim_delay=0.5, post_turn_settle=True)
            if not ok:
                if self.is_running:
                    self.log("[!] Action failed or timed out. Stopping plan execution.")
                else:
                    self.log("[🛑] Plan execution aborted by stop.")
                break

            self._apply_action_result(idx, action, dL, dC, dR)
            self.after(0, self.draw_grid)

            # Inter-step cooldown & pause window (allows human inspection & 5 degree micro-nudges)
            if self.is_running and self.current_action_idx < len(self.planned_actions):
                cooldown = max(0.35, self._cfg['delay'])
                elapsed = 0.0
                while self.is_running and elapsed < cooldown:
                    while self.is_running and self.is_paused:
                        time.sleep(0.1)
                    time.sleep(0.05)
                    elapsed += 0.05

        self.is_running = False
        self.is_paused = False
        self.after(0, lambda: self.btn_run.config(state=tk.NORMAL))
        self.after(0, lambda: self.btn_pause.config(text="⏸ Pause"))
        if self.car_pos == self.goal_pos:
            self.log("[🎉] GOAL REACHED! Successfully completed maze navigation!")
            self.after(0, lambda: messagebox.showinfo("Mission Success", "The car has reached the goal!"))

    def _execute_action(self, action, sim_delay, post_turn_settle):
        """Runs one atomic action (real or simulated). Returns (ok, dL, dC, dR)."""
        if self._cfg['sim']:
            time.sleep(sim_delay)
            return True, 12, 100, 12
        ok, dL, dC, dR = self.client.send_action_and_wait(action, timeout_sec=15.0)
        if ok and post_turn_settle and action in ('L', 'R', 'U'):
            time.sleep(0.3)  # let vibrations dissipate before the next action
        return ok, dL, dC, dR

    def _cells_travelled(self, action_count):
        """Number of cell moves ('N') among the first `action_count` actions of the current plan.
        This is the index into planned_path of the cell the car should currently occupy."""
        return sum(1 for a in self.planned_actions[:action_count] if a == 'N')

    def _apply_action_result(self, idx, action, dL, dC, dR):
        """Advances the believed pose after a completed action, then verifies it against the sensors.
        The plan cursor always advances by exactly one action; localization never rewinds it."""
        next_idx = idx + 1
        if next_idx < len(self.planned_poses):
            pose = self.planned_poses[next_idx]
            self.car_pos = (pose[0], pose[1])
            self.car_heading = pose[2]
        self.current_action_idx = next_idx

        # Only a cell move can change the cell, so turns and nudges are never used to localize.
        if action != 'N' or not self._cfg['auto_correct'] or self._cfg['sim']:
            return
        self._verify_position(self._cells_travelled(next_idx), dL, dC, dR)

    def _fresh_reading(self, min_age=0.15, timeout=1.0):
        """Returns a (dL, dC, dR) telemetry sample taken at least `min_age` s from now, or None."""
        t0 = time.time()
        deadline = t0 + timeout
        while time.time() < deadline:
            sample = self._last_telemetry
            if sample and sample[3] >= t0 + min_age:
                return sample[0], sample[1], sample[2]
            time.sleep(0.05)
        return None

    def _verify_position(self, cell_idx, dL, dC, dR):
        """Compares the sensors with the walls expected at the believed cell.
        A correction is applied only if a second, independent stationary reading agrees."""
        cx, cy, _, _, conf, reason = localize_and_verify(
            self.maze, self.planned_path, cell_idx, dL, dC, dR, self.car_heading
        )
        if conf == "verified":
            return
        if conf == "low":
            self.log(f"[⚠️ LOCALIZATION] Low-confidence: {reason} (keeping assumed position)")
            return

        fresh = self._fresh_reading()
        if fresh is None:
            self.log(f"[⚠️ LOCALIZATION] {reason} Could not get a second reading; keeping assumed position.")
            return
        cx2, cy2, _, _, conf2, reason2 = localize_and_verify(
            self.maze, self.planned_path, cell_idx, *fresh, self.car_heading
        )

        if conf == "high":
            if conf2 == "high" and (cx2, cy2) == (cx, cy):
                self.log(f"[🎯 LOCALIZATION] {reason} Confirmed by second reading; replanning from ({cx},{cy}).")
                self.car_pos = (cx, cy)
                self._replan_from(self.car_pos, self.car_heading)
            else:
                self.log(f"[⚠️ LOCALIZATION] Correction not confirmed by second reading ({reason2}); keeping assumed position.")
        elif conf2 == "mismatch":
            # Neither reading matches the expected cell or its route neighbors. Do not move the car.
            self.log(f"[⚠️ LOCALIZATION] {reason} Confirmed on second reading. Pausing so you can trim the heading.")
            if self.is_running:
                self.is_paused = True
                self.after(0, lambda: self.btn_pause.config(text="▶ Resume"))

    def _replan_from(self, pos, heading):
        """Recomputes the plan from the believed pose and restarts the plan cursor."""
        path = self._solve(pos, self.goal_pos)[0]
        if not path:
            self.log(f"[!] No path from {pos} to {self.goal_pos} after correction. Pausing.")
            if self.is_running:
                self.is_paused = True
            return
        actions, poses = path_to_actions(path, heading)
        self.planned_path = path
        self.planned_poses = poses
        self.planned_actions = actions
        self.current_action_idx = 0
        self.log(f"[Planner] Replanned from {pos}: {len(actions)} actions -> {' '.join(actions)}")

    def step_action(self):
        if self.is_running or self._worker_alive():
            return
        if self.current_action_idx >= len(self.planned_actions):
            self.calculate_path()
            if not self.planned_actions:
                return

        self._snapshot_cfg()
        idx = self.current_action_idx
        action = self.planned_actions[idx]
        self.log(f"[STEP] Single action: '{action}'")

        def _step_worker():
            ok, dL, dC, dR = self._execute_action(action, sim_delay=0.2, post_turn_settle=False)
            if not ok:
                return
            self._apply_action_result(idx, action, dL, dC, dR)
            self.after(0, self.draw_grid)

        self._worker = threading.Thread(target=_step_worker, daemon=True)
        self._worker.start()

    def toggle_pause(self):
        if not self.is_running:
            return
        self.is_paused = not self.is_paused
        if self.is_paused:
            self.btn_pause.config(text="▶ Resume")
            self.log("[⏸] Autonomous execution PAUSED. Use 5° nudges ([ / ]) to trim heading.")
        else:
            self.btn_pause.config(text="⏸ Pause")
            self.log("[▶] Resuming autonomous execution.")

    def trigger_nudge(self, dir_char):
        """Sends a 5-degree nudge command ('<' or '>') to trim the heading."""
        if not self.client.is_connected():
            self.log("[!] Cannot nudge: Not connected to car.")
            return
        dir_name = "Left" if dir_char in ('<', '[') else "Right"
        self.log(f"[TRIM] Nudging 5° {dir_name}...")
        threading.Thread(
            target=lambda: self.client.send_action_and_wait(dir_char, timeout_sec=4.0, block=False),
            daemon=True
        ).start()

    def emergency_stop(self):
        self.is_running = False
        self.is_paused = False
        if hasattr(self, 'btn_pause'):
            self.btn_pause.config(text="⏸ Pause")
        if not self._worker_alive():
            self.btn_run.config(state=tk.NORMAL)   # otherwise the worker re-enables it when it exits
        with self._manual_lock:
            self._manual_held_key = None
        self.client.emergency_stop()
        self.log("[🛑] EMERGENCY STOP ENGAGED.")

    # ---------------- PRESETS ----------------
    def _save_preset(self):
        fpath = filedialog.asksaveasfilename(defaultextension=".json",
                                             filetypes=[("JSON files", "*.json")],
                                             title="Save Maze Preset")
        if fpath:
            data = {
                "maze": self.maze.to_dict(),
                "start": self.start_pos,
                "goal": self.goal_pos,
                "heading": self.heading_var.get()
            }
            with open(fpath, "w") as f:
                json.dump(data, f, indent=2)
            self.log(f"Saved preset to: {os.path.basename(fpath)}")

    def _load_preset(self):
        if self._busy():
            self.log("[!] Loading presets is locked while a plan is running.")
            return
        fpath = filedialog.askopenfilename(filetypes=[("JSON files", "*.json")],
                                           title="Load Maze Preset")
        if fpath and os.path.exists(fpath):
            try:
                with open(fpath, "r") as f:
                    data = json.load(f)
                self.maze = MazeGrid.from_dict(data["maze"])
                self.start_pos = tuple(data.get("start", (0, 0)))
                self.goal_pos = tuple(data.get("goal", (3, 3)))
                self.car_pos = self.start_pos
                self.heading_var.set(data.get("heading", "NORTH"))
                self._on_heading_changed()
                self.calculate_path()
                self.draw_grid()
                self.log(f"Loaded preset: {os.path.basename(fpath)}")
            except Exception as e:
                messagebox.showerror("Error", f"Failed to load preset: {e}")

    # ---------------- BLUETOOTH & TELEMETRY ----------------
    def _refresh_ports(self):
        ports = find_outgoing_bluetooth_ports()
        device_names = [p[0] for p in ports]
        self.port_combo["values"] = device_names
        if device_names:
            self.port_combo.current(0)

    def _toggle_connect(self):
        if self.client.is_connected():
            self.client.disconnect()
            self.btn_connect.config(text="Connect Car")
        else:
            port = self.port_combo.get().strip() or None
            if self.client.connect(port=port):
                self.btn_connect.config(text="Disconnect")

    def _on_telemetry_received(self, dL, dC, dR, mode):
        self._last_telemetry = (dL, dC, dR, time.time())
        # Update prominent live telemetry banner without choking the GUI log
        mode_str = "MANUAL" if mode == 'M' else "RPC_AUTO"
        self.after(0, lambda: self.lbl_telemetry.config(
            text=f"📡 Sensors: L: {dL:2d} cm | C: {dC:2d} cm | R: {dR:2d} cm  [Mode: {mode_str}]",
            fg="#4ade80" if dC > 15 else "#f87171"
        ))

    def _on_client_log(self, msg):
        self.after(0, lambda: self.log(msg))

    def log(self, text):
        if threading.current_thread() is not threading.main_thread():
            self.after(0, lambda: self.log(text))
            return
        timestamp = time.strftime("%H:%M:%S")
        self.txt_log.insert(tk.END, f"[{timestamp}] {text}\n")
        self.txt_log.see(tk.END)


def main():
    app = MazeApp()
    app.mainloop()


if __name__ == "__main__":
    main()
