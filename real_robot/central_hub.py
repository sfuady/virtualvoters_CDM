import socket
import threading
import json
import math
import time
import random

# --- HUB SERVER CONFIG ---
HUB_HOST = "0.0.0.0"
HUB_PORT = 6000

# --- VICON STREAMER CONFIG ---
VICON_HOST = "0.0.0.0"   # Replace with VICON's IP address.
VICON_PORT = 5555              # streamer port

DIST_THRESHOLD_MM = 500.0
ROBOT_BLOCKING_RADIUS_MM = 90.0

# --- LOGGING (JSON Lines) ---
import os
from datetime import datetime

RUN_TS = datetime.now().strftime("%Y%m%d_%H%M%S")

LOG_DIR = "log"
os.makedirs(LOG_DIR, exist_ok=True)

LOG_PATH = f"{LOG_DIR}/{RUN_TS}.jsonl"

log_lock = threading.Lock()
log_file = open(LOG_PATH, "a", buffering=1)

print(f"[LOG] Writing LOG messages to {LOG_PATH}")


def log_json(record: dict):
    with log_lock:
        log_file.write(json.dumps(record) + "\n")

def short_ts(ts: float) -> str:
    sec = int(ts) % 10000
    hund = int((ts - int(ts)) * 100)
    return f"{sec:04d}.{hund:02d}"



# Map numeric robot IDs to Vicon subject names
ROBOT_TO_VICON = {
    1: "TB1",
    2: "TB2",
    3: "TB3",
    4: "TB4",
    5: "TB5",
    6: "TB6",
    7: "TB7",
    8: "TB8",
    9: "TB9",
    10: "TB10",
    11: "TB11",
    12: "TB12",
}

VICON_TO_ROBOT = {v: k for k, v in ROBOT_TO_VICON.items()}


clients = []
client_robot_id = {}   # conn -> int robot id
lock = threading.Lock()

positions = {}         # "TB4" -> {"x": x_mm, "y": y_mm, "ts": unix_time}
pos_lock = threading.Lock()

X_MIN = -500
X_MAX =  1100
Y_MIN = -400
Y_MAX = 1200

def is_outside_boundary(pos):
    """
    pos: (x_mm, y_mm)
    Returns True if outside the rectangular boundary
    """
    x, y = pos
    # print(f"[BOUNDARY] Checking position ({x:.1f}, {y:.1f}) against boundary ")
    return (
        x < X_MIN or x > X_MAX or
        y < Y_MIN or y > Y_MAX
    )

def send_to_robot(robot_id: int, message: str):
    """Send a message to a specific robot if it is connected."""
    with lock:
        for conn, rid in client_robot_id.items():
            if rid == robot_id:
                try:
                    conn.sendall((message + "\n").encode())
                except:
                    pass
                return  # only one connection per robot


def dist_mm(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def vicon_thread():
    """Connect to Vicon streamer and keep updating positions."""
    while True:
        s = None
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.connect((VICON_HOST, VICON_PORT))
            print(f"[VICON] Connected to {VICON_HOST}:{VICON_PORT}")

            buf = b""
            while True:
                chunk = s.recv(4096)
                if not chunk:
                    raise RuntimeError("Vicon connection closed")
                buf += chunk

                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if not line:
                        continue
                    payload = json.loads(line.decode("utf-8", errors="replace"))
                    update_positions_from_payload(payload)

        except Exception as e:
            print(f"[VICON] Error: {e}. Reconnecting in 1s...")
            try:
                if s:
                    s.close()
            except:
                pass
            time.sleep(1.0)


def update_positions_from_payload(payload: dict):
    """Extract subject XY positions from one Vicon JSON frame."""
    subjects = payload.get("subjects", [])
    now = time.time()
    new_positions = {}

    for subj in subjects:
        name = subj.get("name")
        if not name:
            continue

        segments = subj.get("segments", [])
        if not segments:
            continue

        # Segment with same name as subject
        seg = next((sg for sg in segments if sg.get("name") == name), segments[0])

        pos = seg.get("position", {})
        if pos.get("occluded", False):
            continue

        x = float(pos.get("x", 0.0))
        y = float(pos.get("y", 0.0))
        new_positions[name] = {"x": x, "y": y, "ts": now}

        # --- boundary check ---
        if is_outside_boundary((x, y)):
            print(f"[BOUNDARY] OUT: {name} at ({x:.1f}, {y:.1f})")
            robot_id = VICON_TO_ROBOT.get(name)
            if robot_id is not None:
                send_to_robot(robot_id, "OUT")
        else:
            # print(f"[BOUNDARY] IN: {name} at ({x:.1f}, {y:.1f})")
            robot_id = VICON_TO_ROBOT.get(name)
            if robot_id is not None:
                send_to_robot(robot_id, "IN")

    with pos_lock:
        positions.update(new_positions)


def recv_lines(conn, buffer: bytes):
    """
    Receive data from conn and yield complete lines.
    Returns (lines, new_buffer). Lines are decoded str without trailing newline.
    """
    data = conn.recv(1024)
    if not data:
        return None, buffer  # connection closed
    buffer += data

    lines = []
    while b"\n" in buffer:
        raw, buffer = buffer.split(b"\n", 1)
        line = raw.decode("utf-8", errors="replace").strip()
        if line:
            lines.append(line)
    return lines, buffer


def get_pose_for_robot(robot_id: int):
    vicon_name = ROBOT_TO_VICON.get(robot_id)
    if not vicon_name:
        return None
    with pos_lock:
        p = positions.get(vicon_name)
    if not p:
        return None
    return {"x": p["x"], "y": p["y"]}


def parse_brains(brains_str: str):
    # expects: "(1,0,0.620,17),(0,1,0.310,4),..."
    brains_str = brains_str.strip()
    if not brains_str:
        return []

    parts = brains_str.split("),(")
    brains = []
    for i, part in enumerate(parts):
        if i == 0:
            part = part.lstrip("(")
        if i == len(parts) - 1:
            part = part.rstrip(")")
        vals = [v.strip() for v in part.split(",")]
        if len(vals) != 4:
            continue
        brains.append({
            "op": int(vals[0]),
            "st": int(vals[1]),
            "q": float(vals[2]),
            "c": int(vals[3]),
        })
    return brains

def robot_blocks_segment(
    sender_pos,
    receiver_pos,
    other_pos,
    blocking_radius_mm=ROBOT_BLOCKING_RADIUS_MM,
):
    """
    Return True if another robot blocks the straight line between
    the sender and receiver.

    Each position is an (x, y) tuple in millimetres.
    """
    sx, sy = sender_pos
    rx, ry = receiver_pos
    ox, oy = other_pos

    dx = rx - sx
    dy = ry - sy
    segment_length_sq = dx * dx + dy * dy

    if segment_length_sq == 0:
        return False

    # Find where the other robot projects onto the sender-receiver line.
    t = ((ox - sx) * dx + (oy - sy) * dy) / segment_length_sq

    # The robot must be between the sender and receiver.
    if t <= 0.0 or t >= 1.0:
        return False

    closest_x = sx + t * dx
    closest_y = sy + t * dy

    distance_to_line = math.hypot(
        ox - closest_x,
        oy - closest_y,
    )

    return distance_to_line <= blocking_radius_mm


def find_blocking_robot(
    sender_robot,
    receiver_robot,
    sender_pos,
    receiver_pos,
    robot_positions,
    blocking_radius_mm=ROBOT_BLOCKING_RADIUS_MM,
):
    """
    Return the ID of a blocking robot, or None if the path is clear.

    robot_positions format:
        {
            robot_id: (x, y),
            ...
        }
    """
    sx, sy = sender_pos
    rx, ry = receiver_pos

    # Bounding box around the communication path. This cheaply eliminates
    # robots that are clearly too far away to block communication.
    min_x = min(sx, rx) - blocking_radius_mm
    max_x = max(sx, rx) + blocking_radius_mm
    min_y = min(sy, ry) - blocking_radius_mm
    max_y = max(sy, ry) + blocking_radius_mm

    for robot_id, (ox, oy) in robot_positions.items():
        if robot_id in (sender_robot, receiver_robot):
            continue

        if not (min_x <= ox <= max_x and min_y <= oy <= max_y):
            continue

        if robot_blocks_segment(
            sender_pos,
            receiver_pos,
            (ox, oy),
            blocking_radius_mm,
        ):
            return robot_id

    return None

def handle_client(conn, addr):
    print("Connected:", addr)

    buffer = b""
    rid = None

    # --- Registration: read first LINE that must be "ID <robot_id>" ---
    try:
        conn.settimeout(10.0)
        while True:
            lines, buffer = recv_lines(conn, buffer)
            if lines is None:
                raise RuntimeError("No ID received (client closed)")
            if not lines:
                continue

            first_line = lines[0]
            parts = first_line.split()
            if len(parts) != 2 or parts[0].upper() != "ID":
                raise RuntimeError(f"Expected 'ID <num>', got: {first_line}")

            rid = int(parts[1])
            with lock:
                client_robot_id[conn] = rid
            print(f"[HUB] {addr} registered as robot {rid}")

            # Any extra lines already received after ID should be processed.
            leftover_lines = lines[1:]
            break

    except Exception as e:
        print(f"[HUB] Registration failed for {addr}: {e}")
        with lock:
            if conn in clients:
                clients.remove(conn)
        try:
            conn.close()
        except:
            pass
        return
    finally:
        conn.settimeout(None)

    def process_message(msg: str):
        # # Incoming format: "<sender_id> <something> <something>"
        # try:
        #     tokens = msg.split()
        #     sender_robot = int(tokens[0])
        # except Exception:
        #     return

        tokens = msg.split()
        if not tokens:
            return

        # ---- LOG messages: write to file ONLY ----
        if tokens[0] == "LOG":
            if len(tokens) < 3:
                return

            try:
                rid = int(tokens[1])
                op = int(tokens[2])
            except Exception:
                return

            payload_str = " ".join(tokens[3:])

            # Defaults for optional fields
            confidence = None
            entropy = None
            vis = None
            nb = None

            # Split off optional metrics if present
            brains_and_rx, _, extras = payload_str.partition(" CONF ")

            if extras:
                extra_tokens = extras.split()

                try:
                    confidence = float(extra_tokens[0])
                except (IndexError, ValueError):
                    pass

                for i in range(1, len(extra_tokens) - 1, 2):
                    key = extra_tokens[i]
                    value = extra_tokens[i + 1]

                    try:
                        if key == "ENT":
                            entropy = float(value)
                        elif key == "VIS":
                            vis = float(value)
                        elif key == "NB":
                            nb = int(value)
                    except ValueError:
                        pass

            # Parse brains and RX
            brains_str, separator, rx_str = brains_and_rx.partition(" RX ")
            brains = parse_brains(brains_str)

            received = []
            if separator and rx_str != "NONE":
                for item in rx_str.split("),("):
                    item = item.strip("()")
                    values = item.split(",")

                    if len(values) == 2:
                        try:
                            received.append((int(values[0]), int(values[1])))
                        except ValueError:
                            pass

            pose = get_pose_for_robot(rid)
            if isinstance(pose, dict):
                pose["x"] = int(pose.get("x", 0))
                pose["y"] = int(pose.get("y", 0))

            record = {
                "ts": short_ts(time.time()),
                "ID": rid,
                "op": op,
                "pos": pose,
                "vID": brains,
                "RX": received,
            }

            if confidence is not None:
                record["N"] = confidence
            if entropy is not None:
                record["ENT"] = entropy
            if vis is not None:
                record["VIS"] = vis
            if nb is not None:
                record["NB"] = nb

            log_json(record)
            return

        # ---- normal messages: relay ----
        try:
            sender_robot = int(tokens[0])
        except Exception:
            return

        sender_vicon = ROBOT_TO_VICON.get(sender_robot)
        if not sender_vicon:
            return

        # Take one consistent snapshot of all known robot positions.
        # This snapshot will be used for the sender, receivers, and blockers.
        with pos_lock:
            position_snapshot = {}

            for robot_id, vicon_id in ROBOT_TO_VICON.items():
                pos_obj = positions.get(vicon_id)

                if pos_obj is None:
                    continue

                try:
                    position_snapshot[robot_id] = (
                        float(pos_obj["x"]),
                        float(pos_obj["y"]),
                    )
                except (KeyError, TypeError, ValueError):
                    continue

        sp = position_snapshot.get(sender_robot)
        if sp is None:
            return

        # Take a snapshot of the current client connections.
        with lock:
            targets = list(clients)
            robot_ids_by_client = {
                client: client_robot_id.get(client)
                for client in targets
            }

        for c in targets:
            # Do not send the message back to the sender connection.
            if c == conn:
                continue

            recv_robot = robot_ids_by_client.get(c)
            if recv_robot is None:
                continue

            rp = position_snapshot.get(recv_robot)
            if rp is None:
                continue

            real_distance = dist_mm(sp, rp)

            # Simulated distance measurement:
            # Gaussian noise with standard deviation equal to 5% of
            # the real distance.
            noisy_distance = max(
                0.0,
                real_distance + random.gauss(0, 0.05 * real_distance),
            )

            blocking_robot = None

            # Check communication range first.
            if noisy_distance > DIST_THRESHOLD_MM:
                decision = "DROP_DISTANCE"

            else:
                # Only perform the blocking calculation when the receiver
                # is already within communication distance.
                blocking_robot = find_blocking_robot(
                    sender_robot=sender_robot,
                    receiver_robot=recv_robot,
                    sender_pos=sp,
                    receiver_pos=rp,
                    robot_positions=position_snapshot,
                )

                if blocking_robot is not None:
                    decision = "DROP_BLOCKED"
                elif random.random() < 0.10:
                    decision = "DROP_PACKET"
                else:
                    decision = "FORWARD"

            if decision == "FORWARD":
                print(
                    f"[HUB] {decision} "
                    f"{sender_robot}@({sp[0]:.1f},{sp[1]:.1f}) "
                    f"-> {recv_robot}@({rp[0]:.1f},{rp[1]:.1f}) "
                    f"real_dist={real_distance:.1f}mm "
                    f"noisy_dist={noisy_distance:.1f}mm "
                    f"blocker={blocking_robot} "
                    f"msg='{msg}'"
                )

            if decision == "FORWARD":
                try:
                    c.sendall((msg + "\n").encode())
                except OSError:
                    pass

    # Process any messages that arrived in same packet as ID
    for m in leftover_lines:
        process_message(m)

    # --- Main loop ---
    try:
        while True:
            lines, buffer = recv_lines(conn, buffer)
            if lines is None:
                break
            for m in lines:
                process_message(m)
    except Exception:
        pass

    with lock:
        if conn in clients:
            clients.remove(conn)
        client_robot_id.pop(conn, None)

    print("Disconnected:", addr)


def main():
    threading.Thread(target=vicon_thread, daemon=True).start()

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((HUB_HOST, HUB_PORT))
        s.listen()
        print("Hub listening on port", HUB_PORT)

        while True:
            conn, addr = s.accept()
            with lock:
                clients.append(conn)
            threading.Thread(target=handle_client, args=(conn, addr), daemon=True).start()


if __name__ == "__main__":
    main()
