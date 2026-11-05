import tkinter as tk
import asyncio
import threading
import socket
import time
import asyncssh
import os
import glob, json


SESSION = "fleet"
LOG_DIR = "log"   


# Generate robot addresses by appending IDs 1–12 to the prefix.
# Replace BASE_NET with robots' IP prefix.
BASE_NET = "0.0.0."
ROBOT_IDS = list(range(1, 13))  # 1..11
ROBOTS = [f"{BASE_NET}{i}" for i in ROBOT_IDS]


def username_for_host(host: str) -> str:
    robot_id = host.split(".")[-1]  # last octet
    # if robot_id == "1":
    #     return "ubuntu"
    return f"tb{robot_id}"


def display_name_for_host(host: str) -> str:
    robot_id = host.split(".")[-1]
    return f"tb{robot_id}"


# --- Commands ---
BRINGUP = 'export TURTLEBOT3_MODEL=burger; ros2 launch turtlebot3_bringup robot.launch.py'
SAFETY  = 'source ~/cdm_ws/install/setup.bash; ros2 run simple_nav simple_nav_safety --ros-args -p robot_id:={robot_id}'
ESTOP   = 'source ~/cdm_ws/install/setup.bash; ros2 run simple_nav e_stop'
WALK    = 'source ~/cdm_ws/install/setup.bash; ros2 run simple_nav random_walk --ros-args -p robot_id:={robot_id}'
IR      = 'source ~/cdm_ws/install/setup.bash; ros2 run ir_sensor ir_node'
DISPLAY = 'source ~/cdm_ws/install/setup.bash; ros2 run display oled_status'
TELEOP  = 'export TURTLEBOT3_MODEL=burger; ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/cmd_vel_raw'
COMM = 'source ~/cdm_ws/install/setup.bash; ros2 run comm comm_node --ros-args -p robot_id:={robot_id}'

CDM = 'source ~/cdm_ws/install/setup.bash; ros2 run controller cdm_controller --ros-args -p robot_id:={robot_id} -p nbrain:={nbrain}'
# CDM = 'source ~/cdm_ws/install/setup.bash; ros2 run controller cdm_adaptive --ros-args -p robot_id:={robot_id} -p nbrain:={nbrain}' #adaptive VI

ORINIT = 'source ~/cdm_ws/install/setup.bash; ros2 run simple_nav return_to_zero'
RET0 = "source ~/cdm_ws/install/setup.bash; ros2 topic pub --once /return_to_zero std_msgs/msg/Bool '{data: true}'"


BUILD_CODE  = r"bash -lc 'cd ~/cdm_ws && rm -rf build install log && colcon build'"
DELETE_CODE = r"bash -lc 'rm -rf ~/cdm_ws'"

POWEROFF = r"bash -lc 'sudo -n poweroff'"

RESET_TMUX = f"tmux kill-session -t {SESSION} || true"



#reading log
def newest_log_path(log_dir="log") -> str | None:
    files = glob.glob(os.path.join(log_dir, "*.jsonl"))
    if not files:
        return None
    # filename has timestamp YYYYmmdd_HHMMSS so lexicographic max works
    return max(files)

def load_last_record_per_robot(log_path: str) -> dict[int, dict]:
    """
    Returns {robot_id: last_record_seen_in_file}
    Assumes file is in chronological append order (JSONL).
    """
    last = {}
    with open(log_path, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            rid = rec.get("ID") or rec.get("robot_id")
            if rid is None:
                continue
            try:
                rid = int(rid)
            except Exception:
                continue
            last[rid] = rec
    return last

def first_last_ts_in_file(log_path: str) -> tuple[float | None, float | None]:
    first_ts = None
    last_ts = None
    with open(log_path, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
                ts = float(rec.get("ts"))
            except Exception:
                continue

            if first_ts is None:
                first_ts = ts
            last_ts = ts

    return first_ts, last_ts


def opinion_percent_from_record(rec: dict) -> int:
    vids = rec.get("vID") or rec.get("brains") or []
    if not vids:
        return 0
    ones = sum(1 for b in vids if int(b.get("op", 0)) == 1)
    return int(round(100 * ones / len(vids)))



def ensure_tmux_cmd():
    # Creates session if missing and creates any missing windows
    return f"""
set -e
command -v tmux >/dev/null 2>&1 || (echo "tmux not installed" && exit 2)

# Create session if missing
if ! tmux has-session -t {SESSION} 2>/dev/null; then
  tmux new-session -d -s {SESSION} -n bringup bash
fi

ensure_win() {{
  name="$1"
  if ! tmux list-windows -t {SESSION} -F '#{{window_name}}' | grep -qx "$name"; then
    tmux new-window -t {SESSION} -n "$name" bash
  fi
}}

ensure_win bringup
ensure_win safety
ensure_win estop
ensure_win walk
ensure_win ir
ensure_win display
ensure_win teleop
ensure_win comm 
ensure_win cdm
ensure_win orinit
ensure_win ret0


echo "OK"
""".strip()


def send(window: str, keys: str) -> str:
    return f"tmux send-keys -t {SESSION}:{window} {keys}"


def cmd(command: str) -> str:
    safe = command.replace('"', '\\"')
    return f"\"{safe}\" C-m"


# --- SSH fanout (with per-robot result) ---
async def run_on_robot(host, cmdline):
    """
    Returns: (host, ok, exit_status, message)
      - ok True means SSH succeeded and remote command exit_status==0
      - message contains stderr or exception string
    """
    try:
        async with asyncssh.connect(
            host,
            username=username_for_host(host),
            known_hosts=None,
            connect_timeout=3.0,
        ) as conn:
            r = await conn.run(cmdline, check=False)
            ok = (r.exit_status == 0)
            msg = (r.stderr or "").strip()
            return (host, ok, r.exit_status, msg)
    except Exception as e:
        return (host, False, None, str(e))


async def fanout(hosts, cmdline):
    results = await asyncio.gather(*(run_on_robot(h, cmdline) for h in hosts), return_exceptions=False)
    return results

# --- Code copy (local PC -> robot) ---
LOCAL_CDM_WS = os.path.abspath("cdm_ws")  # expects ./cdm_ws next to this script


def remote_home_for_host(host: str) -> str:
    # explicit home path instead of relying on "~"
    u = username_for_host(host)
    return f"/home/{u}"


async def copy_cdm_ws_to_robot(host: str):
    """
    Copies local ./cdm_ws to remote ~/cdm_ws.
    Returns: (host, ok, message)
    """
    if not os.path.isdir(LOCAL_CDM_WS):
        return (host, False, f"Local folder not found: {LOCAL_CDM_WS}")

    try:
        async with asyncssh.connect(
            host,
            username=username_for_host(host),
            known_hosts=None,
            connect_timeout=8.0,
        ) as conn:
            home = remote_home_for_host(host)

            # Start clean 
            await conn.run(f"rm -rf {home}/cdm_ws && mkdir -p {home}", check=False)

            # Copy directory into home. This creates {home}/cdm_ws
            await asyncssh.scp(LOCAL_CDM_WS, (conn, home), recurse=True)

        return (host, True, "copied")
    except Exception as e:
        return (host, False, str(e))


async def copy_fanout(hosts):
    return await asyncio.gather(*(copy_cdm_ws_to_robot(h) for h in hosts), return_exceptions=False)



# --- Status checks ---
def tcp_check(host: str, port: int = 22, timeout: float = 0.35) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


async def tmux_exists(host: str) -> bool:
    try:
        async with asyncssh.connect(host, username=username_for_host(host), known_hosts=None, connect_timeout=3.0) as conn:
            r = await conn.run(f"tmux has-session -t {SESSION}", check=False)
            return (r.exit_status == 0)
    except Exception:
        return False


# --- tmux log capture ---
async def tmux_tail(host: str, window: str, lines: int = 2) -> str:
    """
    Return the last `lines` lines from tmux window scrollback.
    """
    cmdline = f"tmux capture-pane -p -t {SESSION}:{window} -S -{lines}"
    try:
        async with asyncssh.connect(host, username=username_for_host(host), known_hosts=None, connect_timeout=3.0) as conn:
            r = await conn.run(cmdline, check=False)
            if r.exit_status != 0:
                err = (r.stderr or "").strip()
                return f"[ERROR] tmux capture failed (exit={r.exit_status})\n{err}"
            return r.stdout
    except Exception as e:
        return f"[ERROR] SSH failed: {e}"


# --- Tkinter UI ---
root = tk.Tk()
root.title("TurtleBot CDM Controller")

# Keep latest ONLINE/OFFLINE state here (updated by status thread)
online_state = {h: False for h in ROBOTS}

# Selection checkboxes
select_vars = {h: tk.BooleanVar(value=False) for h in ROBOTS}  # default select none

# Status table variables
status_vars = {}
run_vars = {}
run_state = {h: set() for h in ROBOTS}  # host -> set of letters, e.g. {"B","D","T"}


table = tk.Frame(root)
table.pack(padx=10, pady=10, fill="x")

tk.Label(table, text="Use", width=6, anchor="w").grid(row=0, column=0, sticky="w")
tk.Label(table, text="Robot", width=16, anchor="w").grid(row=0, column=1, sticky="w")
tk.Label(table, text="SSH", width=12, anchor="w").grid(row=0, column=2, sticky="w")
tk.Label(table, text="Status", width=12, anchor="w").grid(row=0, column=3, sticky="w")
# tk.Label(table, text="Opinion", width=12, anchor="w").grid(row=0, column=4, sticky="w")



# Log viewer selection vars
selected_robot = tk.StringVar(value=ROBOTS[0])
selected_window = tk.StringVar(value="bringup")


def make_select_robot_callback(host: str):
    def _cb(_evt):
        selected_robot.set(host)
    return _cb

# ---------------- Opinion bar helpers ----------------

import random

# opinion values (0–100)
opinion_value = {h: 0 for h in ROBOTS}
opinion_canvas = {}
ir_labels = {}
opinion_header_var = tk.StringVar(value="Opinion")
tk.Label(table, textvariable=opinion_header_var, width=20, anchor="w").grid(row=0, column=4, sticky="w")


def draw_opinion_bar(canvas, percent):
    canvas.delete("all")

    width = int(canvas["width"])
    height = int(canvas["height"])

    green_w = int(width * percent / 100)

    if green_w > 0:
        canvas.create_rectangle(
            0, 0, green_w, height,
            fill="green", outline=""
        )

    if green_w < width:
        canvas.create_rectangle(
            green_w, 0, width, height,
            fill="red", outline=""
        )

def draw_initial_bar(canvas):
    canvas.delete("all")
    width = int(canvas["width"])
    height = int(canvas["height"])
    canvas.create_rectangle(0, 0, width, height, fill="gray", outline="")


def refresh_opinion_bars_from_latest_log():
    path = newest_log_path(LOG_DIR)
    if not path:
        opinion_header_var.set("Opinion")
        return

    # update header elapsed time
    first_ts, last_ts = first_last_ts_in_file(path)
    if first_ts is not None and last_ts is not None and last_ts >= first_ts:
        elapsed = last_ts - first_ts
        opinion_header_var.set(f"Opinion ({elapsed:.1f}s)")
    else:
        opinion_header_var.set("Opinion")

    last_by_rid = load_last_record_per_robot(path)

    for host, canvas in opinion_canvas.items():
        rid = robot_int_id_for_host(host)
        rec = last_by_rid.get(rid)
        if not rec:
            continue

        percent = opinion_percent_from_record(rec)
        opinion_value[host] = percent
        draw_opinion_bar(canvas, percent)

        # try:
        #     bw = asyncio.run(read_ir_counts(host))
        #     ir_labels[host].config(text=bw)
        # except Exception:
        #     pass


def opinion_tick():
    refresh_opinion_bars_from_latest_log()
    root.after(500, opinion_tick)   # update twice per second



for idx, host in enumerate(ROBOTS, start=1):
    tk.Checkbutton(table, variable=select_vars[host]).grid(row=idx, column=0, sticky="w")

    # clickable robot label -> selects in log viewer
    robot_lbl = tk.Label(table, text=f"{display_name_for_host(host)}", width=16, anchor="w", cursor="hand2")
    robot_lbl.grid(row=idx, column=1, sticky="w")
    robot_lbl.bind("<Button-1>", make_select_robot_callback(host))

    status_vars[host] = tk.StringVar(value="…")
    tk.Label(table, textvariable=status_vars[host], width=12, anchor="w").grid(row=idx, column=2, sticky="w")
    run_vars[host] = tk.StringVar(value="—")
    tk.Label(table, textvariable=run_vars[host], width=12, anchor="w").grid(row=idx, column=3, sticky="w")

    # Opinion bar (green = %, red = remainder)
    bar = tk.Canvas(table, width=40, height=10, highlightthickness=0)
    bar.grid(row=idx, column=4, sticky="w", padx=(4,0))

    opinion_canvas[host] = bar
    draw_initial_bar(bar)

    # lbl = tk.Label(table, text="0/0", width=6, anchor="w")
    # lbl.grid(row=idx, column=5, sticky="w", padx=(4,0))
    # ir_labels[host] = lbl

root.after(500, opinion_tick)


# Selector buttons
selectors = tk.Frame(root)
selectors.pack(padx=10, pady=(0, 10), fill="x")


def set_all(val: bool):
    for h in ROBOTS:
        select_vars[h].set(val)


def set_online_only():
    for h in ROBOTS:
        select_vars[h].set(bool(online_state.get(h, False)))


tk.Button(selectors, text="Select All", command=lambda: set_all(True)).pack(side="left", padx=5)
tk.Button(selectors, text="Select None", command=lambda: set_all(False)).pack(side="left", padx=5)
tk.Button(selectors, text="Select Online", command=set_online_only).pack(side="left", padx=5)

# Log + feedback area
log_frame = tk.LabelFrame(root, text="Action log")
log_frame.pack(padx=10, pady=(0, 10), fill="both", expand=False)

log_text = tk.Text(log_frame, height=8, wrap="word")
log_text.pack(fill="both", expand=True, padx=5, pady=5)


def log(msg: str):
    log_text.insert("end", msg + "\n")
    log_text.see("end")


# Action helper: send to selected (and only online)
def get_selected_hosts(only_online: bool = True):
    selected = [h for h in ROBOTS if select_vars[h].get()]
    if only_online:
        selected = [h for h in selected if online_state.get(h, False)]
    return selected


def action_selected(cmdline, label="ACTION", only_online: bool = True):
    hosts = get_selected_hosts(only_online=only_online)

    root.after(0, lambda: log(f"\n[{label}] -> {len(hosts)} robot(s): " +
                             (", ".join(hosts) if hosts else "(none)")))

    def _runner():
        try:
            results = asyncio.run(fanout(hosts, cmdline))

            ok_hosts = [h for (h, ok, code, msg) in results if ok]
            bad = [(h, code, msg) for (h, ok, code, msg) in results if not ok]

            def _report():
                log(f"[{label}] OK={len(ok_hosts)} FAIL={len(bad)}")
                if ok_hosts:
                    log("  OK:   " + ", ".join(ok_hosts))

                update_run_state_from_label(label, ok_hosts)
                for (h, code, msg) in bad:
                    code_s = "None" if code is None else str(code)
                    msg = msg.strip()
                    msg_short = (msg[:200] + "…") if len(msg) > 200 else msg
                    log(f"  FAIL: {h} (exit={code_s}) {msg_short}")

            root.after(0, _report)

        except Exception as e:
            msg = str(e)
            root.after(0, lambda m=msg: log(f"[{label}] INTERNAL ERROR: {m}"))

    threading.Thread(target=_runner, daemon=True).start()

def action_selected_many(actions, only_online: bool = True):
    """
    actions can be:
      - (label, cmdline)                     [old style]
      - (label, host, cmdline_for_that_host) [new per-host style]
    """
    for item in actions:
        if len(item) == 2:
            label, cmdline = item
            action_selected(cmdline, label=label, only_online=only_online)
        else:
            label, host, cmdline = item

            # run only on that one host (and require online)
            if only_online and not online_state.get(host, False):
                root.after(0, lambda l=label, h=host: log(f"[{l}] SKIP {h} (offline)"))
                continue

            root.after(0, lambda l=label, h=host: log(f"\n[{l}] -> {h}"))

            def _runner(_host=host, _cmd=cmdline, _label=label):
                try:
                    results = asyncio.run(fanout([_host], _cmd))
                    (h, ok, code, msg) = results[0]

                    def _report():
                        if ok:
                            log(f"[{_label}] OK: {h}")
                            update_run_state_from_label(f"START {_label.split()[1]}", [h])
                        else:
                            code_s = "None" if code is None else str(code)
                            msg_short = ((msg or "")[:200] + "…") if msg and len(msg) > 200 else (msg or "")
                            log(f"[{_label}] FAIL: {h} (exit={code_s}) {msg_short}")

                    root.after(0, _report)

                except Exception as e:
                    root.after(0, lambda: log(f"[{_label}] INTERNAL ERROR: {e}"))

            threading.Thread(target=_runner, daemon=True).start()


def action_selected_copy(label="COPY CODE", only_online: bool = True):
    hosts = get_selected_hosts(only_online=only_online)

    root.after(0, lambda: log(f"\n[{label}] -> {len(hosts)} robot(s): " +
                             (", ".join(hosts) if hosts else "(none)")))

    def _runner():
        try:
            results = asyncio.run(copy_fanout(hosts))

            ok_hosts = [h for (h, ok, msg) in results if ok]
            bad = [(h, msg) for (h, ok, msg) in results if not ok]

            def _report():
                log(f"[{label}] OK={len(ok_hosts)} FAIL={len(bad)}")
                if ok_hosts:
                    log("  OK:   " + ", ".join(ok_hosts))
                for (h, msg) in bad:
                    msg = (msg or "").strip()
                    msg_short = (msg[:200] + "…") if len(msg) > 200 else msg
                    log(f"  FAIL: {h} {msg_short}")

            root.after(0, _report)

        except Exception as e:
            root.after(0, lambda: log(f"[{label}] INTERNAL ERROR: {e}"))

    threading.Thread(target=_runner, daemon=True).start()


def render_run_codes(host: str) -> str:
    # consistent ordering in the UI
    order = ["B", "S", "E", "W", "I", "D", "T", "C", "M", "O"]
    s = run_state.get(host, set())
    out = "".join([c for c in order if c in s])
    return out if out else "—"

def apply_run_vars_for_hosts(hosts):
    for h in hosts:
        run_vars[h].set(render_run_codes(h))

def update_run_state_from_label(label: str, ok_hosts):
    """
    label examples:
      START BRINGUP
      STOP DISPLAY
    """
    if label.startswith("START "):
        feat = label[len("START "):].strip()
        code = FEATURE_CODE.get(feat)
        if not code:
            return
        for h in ok_hosts:
            run_state[h].add(code)
        apply_run_vars_for_hosts(ok_hosts)

    elif label.startswith("STOP "):
        feat = label[len("STOP "):].strip()
        code = FEATURE_CODE.get(feat)
        if not code:
            return
        for h in ok_hosts:
            run_state[h].discard(code)
        apply_run_vars_for_hosts(ok_hosts)


# Buttons
btns = tk.Frame(root)
btns.pack(padx=10, pady=10, fill="x")

tk.Button(
    btns, text="Connect", width=18,
    command=lambda: action_selected(ensure_tmux_cmd(), label="CONNECT")
).grid(row=0, column=0, padx=5, pady=4)

tk.Button(
    btns, text="Copy Code", width=18,
    command=lambda: action_selected_copy(label="COPY CODE", only_online=True)
).grid(row=0, column=1, padx=5, pady=4)

tk.Button(
    btns, text="Build Code", width=18,
    command=lambda: action_selected(BUILD_CODE, label="BUILD CODE", only_online=True)
).grid(row=0, column=2, padx=5, pady=4)

tk.Button(
    btns, text="Delete Code", width=18,
    command=lambda: action_selected(DELETE_CODE, label="DELETE CODE", only_online=True)
).grid(row=0, column=3, padx=5, pady=4)

tk.Button(
    btns, text="Poweroff", width=18,
    command=lambda: action_selected(POWEROFF, label="POWEROFF", only_online=True)
).grid(row=0, column=4, padx=5, pady=4)



# --- Command selection ---
FEATURES = {
    "Bringup"   :  ("bringup", BRINGUP),
    "Safety"    :   ("safety",  SAFETY),
    "E-STOP"    :   ("estop",   ESTOP),
    "Random Walk":     ("walk",    WALK),
    "IR Sensor" :       ("ir",      IR),
    "Display"   :  ("display", DISPLAY),
    "Teleop"    :   ("teleop",  TELEOP),
    "Comm"      :   ("comm",    COMM),    
    "CDM"       : ("cdm",     CDM), 
    "OrInit"    : ("orinit",  ORINIT),
}

FEATURE_CODE = {
    "BRINGUP": "B",
    "SAFETY": "S",
    "E-STOP": "E",
    "RANDOM WALK": "W",
    "IR SENSOR": "I",
    "DISPLAY": "D",
    "TELEOP": "T",
    "COMM": "C", 
    "CDM": "M", 
    "ORINIT": "O",  
}


def robot_id_for_host(host: str) -> str:
    return host.split(".")[-1]  # last octet as string

def robot_int_id_for_host(host: str) -> int:
    return int(host.split(".")[-1])


def format_command_for_host(command: str, host: str) -> str:
    # Replace {robot_id} if present; otherwise unchanged
    try:
        nb = int(nbrain_var.get())
    except Exception:
        nb = 1

    return command.format(robot_id=robot_id_for_host(host),nbrain=nb)

def ret0_publish():
    # runs in tmux window "ret0" on all selected robots
    action_selected(send("ret0", cmd(RET0)), label="RET0", only_online=True)


feature_vars = {name: tk.BooleanVar(value=0) for name in FEATURES}

nbrain_var = tk.IntVar(value=1)  # default


features_frame = tk.LabelFrame(root, text="Command")
features_frame.pack(padx=10, pady=(0, 10), fill="x")

# Split into two rows manually
row1 = ["Bringup", "Safety", "E-STOP", "Random Walk", "IR Sensor", "Display", "Comm", "CDM",]
row2 = ["Teleop", "OrInit"]

# ----- Row 1 -----
col = 0
for name in row1:
    tk.Checkbutton(features_frame, text=name, variable=feature_vars[name]).grid(
        row=0, column=col, sticky="w", padx=8, pady=4
    )
    if name == "CDM":
        tk.Label(features_frame, text="vID:").grid(
            row=0, column=col+1, sticky="e", padx=(0, 2)
        )
        tk.Entry(features_frame, textvariable=nbrain_var, width=6).grid(
            row=0, column=col+2, sticky="w", padx=(0, 8)
        )
        col += 3
    else:
        col += 1

# ----- Row 2 -----
col = 0
for name in row2:
    tk.Checkbutton(features_frame, text=name, variable=feature_vars[name]).grid(
        row=1, column=col, sticky="w", padx=8, pady=4
    )
    if name == "OrInit":
        tk.Button(features_frame, text="Ret0", width=6, command=ret0_publish).grid(
            row=1, column=col+1, sticky="w", padx=(0, 8), pady=4
        )
        col += 2
    else:
        col += 1




def selected_features():
    return [name for name, var in feature_vars.items() if var.get()]


def start_selected_actions():
    actions = []
    feats = selected_features()
    hosts = get_selected_hosts(only_online=True)

    for name in feats:
        window, command_tpl = FEATURES[name]

        for host in hosts:
            command = format_command_for_host(command_tpl, host)
            actions.append((f"START {name.upper()} ({display_name_for_host(host)})",
                            host,
                            send(window, cmd(command))))
    return actions


def stop_selected_actions():
    actions = []
    for name in selected_features():
        window, _ = FEATURES[name]
        actions.append((f"STOP {name.upper()}", send(window, "C-c")))
    return actions


total_cols = len(FEATURES)

mid = total_cols // 2

tk.Button(
    features_frame,
    text="Start Commands",
    width=18,
    command=lambda: action_selected_many(start_selected_actions())
).grid(row=2, column=0, columnspan=mid, pady=(8, 6), sticky="w")

tk.Button(
    features_frame,
    text="Stop Commands",
    width=18,
    command=lambda: action_selected_many(stop_selected_actions())
).grid(row=2, column=mid, columnspan=total_cols - mid, pady=(8, 6), sticky="e")


# Container for Teleop + E-STOP pads------------------------
control_frame = tk.Frame(root)
control_frame.pack(padx=10, pady=(0, 10))

# Teleop pad

teleop_frame = tk.LabelFrame(control_frame, text="Teleop")
teleop_frame.grid(row=0, column=1, padx=10, pady=5)

def teleop_send_key(k: str):
    action_selected(send("teleop", k), label=f"TELEOP {k.upper()}")

btn_w = tk.Button(teleop_frame, text="W", width=2, height=1,
                  command=lambda: teleop_send_key("w"))
btn_a = tk.Button(teleop_frame, text="A", width=2, height=1,
                  command=lambda: teleop_send_key("a"))
btn_s = tk.Button(teleop_frame, text="S", width=2, height=1,
                  command=lambda: teleop_send_key("s"))
btn_d = tk.Button(teleop_frame, text="D", width=2, height=1,
                  command=lambda: teleop_send_key("d"))
btn_x = tk.Button(teleop_frame, text="X", width=2, height=1,
                  command=lambda: teleop_send_key("x"))

btn_w.grid(row=0, column=1, padx=1, pady=1)
btn_a.grid(row=1, column=0, padx=1, pady=1)
btn_s.grid(row=1, column=1, padx=1, pady=1)
btn_d.grid(row=1, column=2, padx=1, pady=1)
btn_x.grid(row=2, column=1, padx=1, pady=1)

# E-STOP pad

estop_frame = tk.LabelFrame(control_frame, text="E-STOP")
estop_frame.grid(row=0, column=0, padx=10, pady=5, sticky="n")

def estop_stop():
    action_selected(send("estop", "s C-m"), label="ESTOP STOP")

def estop_run():
    action_selected(send("estop", "r C-m"), label="ESTOP RUN")

btn_stop = tk.Button(estop_frame, text="STOP", width=8, height=2,
                     fg="red",
                     command=estop_stop)

btn_run = tk.Button(estop_frame, text="RUN", width=8, height=2,
                    fg="green",
                    command=estop_run)

btn_stop.grid(row=0, column=0, padx=4, pady=4)
btn_run.grid(row=1, column=0, padx=4, pady=4)


# ---------------- Log Viewer (Robots) ----------------
viewer = tk.LabelFrame(root, text="Log Viewer (select robot + window, shows last N lines)")
viewer.pack(padx=10, pady=(0, 10), fill="both", expand=True)

robot_labels = {h: f"{display_name_for_host(h)}@{h}" for h in ROBOTS}
robot_label_var = tk.StringVar(value=robot_labels[selected_robot.get()])


def _update_robot_label(*_):
    robot_label_var.set(robot_labels[selected_robot.get()])


selected_robot.trace_add("write", _update_robot_label)

log_lines = tk.IntVar(value=2)
auto_refresh = tk.BooleanVar(value=False)

tk.Label(viewer, text="Robot:").grid(row=0, column=0, sticky="e", padx=5, pady=5)
tk.OptionMenu(viewer, selected_robot, *ROBOTS).grid(row=0, column=1, sticky="w", padx=5, pady=5)
tk.Label(viewer, textvariable=robot_label_var).grid(row=0, column=2, sticky="w", padx=5, pady=5)

tk.Label(viewer, text="Window:").grid(row=0, column=3, sticky="e", padx=5, pady=5)
tk.OptionMenu(viewer, selected_window, "bringup", "safety", "estop", "walk", "ir", "display", "teleop", "comm","cdm","orinit","ret0").grid(
    row=0, column=4, sticky="w", padx=5, pady=5
)

tk.Label(viewer, text="Lines:").grid(row=0, column=5, sticky="e", padx=5, pady=5)
tk.Spinbox(viewer, from_=2, to=200, increment=2, textvariable=log_lines, width=6).grid(
    row=0, column=6, sticky="w", padx=5, pady=5
)

viewer_text = tk.Text(viewer, height=14, wrap="none")
viewer_text.grid(row=2, column=0, columnspan=7, sticky="nsew", padx=5, pady=5)


def refresh_logs():
    host = selected_robot.get()
    window = selected_window.get()
    lines = int(log_lines.get())

    def _runner():
        out = asyncio.run(tmux_tail(host, window, lines=lines))

        def _apply():
            viewer_text.delete("1.0", "end")
            viewer_text.insert("1.0", out)

        root.after(0, _apply)

    threading.Thread(target=_runner, daemon=True).start()


tk.Button(viewer, text="Refresh", command=refresh_logs).grid(row=1, column=0, padx=5, pady=5, sticky="w")
tk.Checkbutton(viewer, text="Auto refresh (1s)", variable=auto_refresh).grid(row=1, column=1, padx=5, pady=5, sticky="w")


def auto_tick():
    if auto_refresh.get():
        refresh_logs()
    root.after(1000, auto_tick)


root.after(1000, auto_tick)

viewer.grid_columnconfigure(2, weight=1)
viewer.grid_rowconfigure(2, weight=1)

# Background status updater
stop_flag = False


def status_loop():
    tmux_check_every = 5
    tick = 0
    while not stop_flag:
        tick += 1

        ssh_online = {host: tcp_check(host, 22, timeout=0.35) for host in ROBOTS}

        for h, ok in ssh_online.items():
            online_state[h] = ok

        def _apply_ssh():
            for host, ok in ssh_online.items():
                status_vars[host].set("ONLINE" if ok else "OFFLINE")
                if not ok:
                    run_vars[host].set("—")
                else:
                    run_vars[host].set(render_run_codes(host))


        root.after(0, _apply_ssh)

        time.sleep(1.0)


threading.Thread(target=status_loop, daemon=True).start()


def on_close():
    global stop_flag
    stop_flag = True

    # reset selected robots 
    hosts = [h for h in ROBOTS if select_vars[h].get()]

    if hosts:
        def _runner():
            try:
                asyncio.run(fanout(hosts, RESET_TMUX))
            except Exception as e:
                pass

        t = threading.Thread(target=_runner, daemon=True)
        t.start()

        # give SSH a brief moment to send commands
        t.join(timeout=1.0)

    root.destroy()



root.protocol("WM_DELETE_WINDOW", on_close)
root.mainloop()
