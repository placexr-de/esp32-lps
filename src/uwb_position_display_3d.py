#!/usr/bin/env python3
"""Live 3D view of Makerfabs ESP32-UWB / Bitcraze LPS anchor telemetry.
"""

import json
import math
import socket
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# Must match UDP_PORT in mflps-tag.ino
UDP_BIND_IP = "0.0.0.0"
UDP_PORT = 5005

# Use 3 for full 3D multilateration. 
# Use 2 only if tag height is known; in that case set FIXED_TAG_Z to the known height in metres.
POSITION_DIMENSION = 3
FIXED_TAG_Z = 0.5

SHOW_RANGE_LINES = True
MAX_TRAIL_POINTS = 300
SOCKET_BUFFER_BYTES = 8192
UI_REFRESH_SECONDS = 0.04
AXIS_PADDING_METRES = 0.55


def solve_linear_system(matrix, vector):
    """Solve a small dense linear system using Gaussian elimination."""
    n = len(vector)
    a = [list(map(float, matrix[i])) + [float(vector[i])] for i in range(n)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda row: abs(a[row][col]))
        if abs(a[pivot][col]) < 1e-10:
            return None
        a[col], a[pivot] = a[pivot], a[col]
        divisor = a[col][col]
        for j in range(col, n + 1):
            a[col][j] /= divisor
        for row in range(n):
            if row == col:
                continue
            factor = a[row][col]
            for j in range(col, n + 1):
                a[row][j] -= factor * a[col][j]
    return [a[i][n] for i in range(n)]


def range_cost(position, anchors):
    total = 0.0
    for anchor in anchors:
        dx = position[0] - anchor["x"]
        dy = position[1] - anchor["y"]
        dz = position[2] - anchor["z"]
        predicted = math.sqrt(dx * dx + dy * dy + dz * dz)
        residual = predicted - anchor["range_m"]
        total += residual * residual
    return total


def gauss_newton(start, anchors, dimensions):
    """Fit tag coordinates to measured anchor ranges with Gauss-Newton."""
    position = list(start)
    if dimensions == 2:
        position[2] = FIXED_TAG_Z

    for _ in range(40):
        normal = [[0.0] * dimensions for _ in range(dimensions)]
        gradient = [0.0] * dimensions

        for anchor in anchors:
            dx = position[0] - anchor["x"]
            dy = position[1] - anchor["y"]
            dz = position[2] - anchor["z"]
            predicted = math.sqrt(dx * dx + dy * dy + dz * dz)
            if predicted < 1e-8:
                predicted = 1e-8
            residual = predicted - anchor["range_m"]
            jacobian = [dx / predicted, dy / predicted]
            if dimensions == 3:
                jacobian.append(dz / predicted)

            for i in range(dimensions):
                gradient[i] += jacobian[i] * residual
                for j in range(dimensions):
                    normal[i][j] += jacobian[i] * jacobian[j]

        for i in range(dimensions):
            normal[i][i] += 1e-8

        delta = solve_linear_system(normal, [-value for value in gradient])
        if delta is None:
            return None
        for i in range(dimensions):
            position[i] += delta[i]
        if dimensions == 2:
            position[2] = FIXED_TAG_Z
        if math.sqrt(sum(value * value for value in delta)) < 1e-5:
            break

    if not all(math.isfinite(value) for value in position):
        return None
    return position


def estimate_position(anchors, previous_position=None):
    dimensions = POSITION_DIMENSION
    required = 4 if dimensions == 3 else 3
    if len(anchors) < required:
        return None

    if previous_position is not None:
        starts = [list(previous_position)]
    else:
        mean_x = sum(a["x"] for a in anchors) / len(anchors)
        mean_y = sum(a["y"] for a in anchors) / len(anchors)
        mean_z = sum(a["z"] for a in anchors) / len(anchors)
        starts = [[mean_x, mean_y, mean_z]]
        if dimensions == 3:
            min_z = min(a["z"] for a in anchors)
            max_z = max(a["z"] for a in anchors)
            starts.extend([[mean_x, mean_y, min_z - 0.5],
                           [mean_x, mean_y, max_z + 0.5]])

    candidates = []
    for start in starts:
        result = gauss_newton(start, anchors, dimensions)
        if result is not None:
            candidates.append((range_cost(result, anchors), result))
    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1]


def extract_positions(payload):
    """Return all anchors that have supplied a position, regardless of range."""
    result = {}
    for item in payload.get("anchors", []):
        try:
            if not item.get("has_position", False):
                continue
            anchor_id = int(item["id"])
            xyz = (float(item["x"]), float(item["y"]), float(item["z"]))
            if not all(math.isfinite(value) for value in xyz):
                continue
            result[anchor_id] = {
                "id": anchor_id,
                "x": xyz[0], "y": xyz[1], "z": xyz[2],
            }
        except (KeyError, TypeError, ValueError):
            continue
    return result


def normalize_snapshot(payload):
    """Extract anchors with both position and range data for solving."""
    result = []
    for item in payload.get("anchors", []):
        if not item.get("has_position", False) or not item.get("has_range", False):
            continue
        try:
            values = {
                "id": int(item["id"]),
                "x": float(item["x"]),
                "y": float(item["y"]),
                "z": float(item["z"]),
                "range_m": float(item["range_m"]),
                "range_timestamp_ms": int(item.get("range_timestamp_ms", 0)),
            }
            if not all(math.isfinite(values[key]) for key in ("x", "y", "z", "range_m")):
                continue
            if values["range_m"] <= 0.0:
                continue
            result.append(values)
        except (KeyError, TypeError, ValueError):
            continue
    return result


def residual_rms(position, anchors):
    """Return range residual RMS in metres (diagnostic, not an accuracy bound)."""
    if not anchors:
        return float("nan")
    squared = []
    for anchor in anchors:
        dx = position[0] - anchor["x"]
        dy = position[1] - anchor["y"]
        dz = position[2] - anchor["z"]
        predicted = math.sqrt(dx * dx + dy * dy + dz * dz)
        squared.append((predicted - anchor["range_m"]) ** 2)
    return math.sqrt(sum(squared) / len(squared))


def set_equal_axis_limits(ax, anchors, solution=None):
    """Set cubic axis bounds so metre scales are visually comparable."""
    points = [(a["x"], a["y"], a["z"]) for a in anchors.values()]
    if solution is not None:
        points.append(tuple(solution))
    if not points:
        return

    mins = [min(point[i] for point in points) for i in range(3)]
    maxs = [max(point[i] for point in points) for i in range(3)]
    side = max(maxs[i] - mins[i] for i in range(3)) + 2.0 * AXIS_PADDING_METRES
    side = max(side, 1.0)
    centers = [(mins[i] + maxs[i]) / 2.0 for i in range(3)]
    half = side / 2.0
    ax.set_xlim(centers[0] - half, centers[0] + half)
    ax.set_ylim(centers[1] - half, centers[1] + half)
    ax.set_zlim(centers[2] - half, centers[2] + half)
    ax.set_box_aspect((1, 1, 1))


def main():
    plt.ion()
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection="3d")
    fig.canvas.manager.set_window_title("Makerfabs ESP32-UWB — Live 3D Position")
    fig.suptitle("UWB Tag Position — 3D Multilateration", fontsize=15, y=0.97)

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z / height (m)")
    ax.grid(True)
    ax.view_init(elev=25, azim=-58)

    anchor_scatter = ax.scatter([], [], [], c="green", marker="^", s=95,
                                depthshade=True, label="Anchors")
    tag_scatter = ax.scatter([], [], [], c="blue", marker="o", s=115,
                             depthshade=True, label="Estimated tag")
    (trail_line,) = ax.plot([], [], [], color="blue", linewidth=1.5, alpha=0.55)

    anchor_texts = {}
    range_lines = {}
    tag_text = None
    status_text = fig.text(0.08, 0.025, "Waiting for ESP32 UDP telemetry...", fontsize=9)
    fig.legend(handles=[
        Line2D([0], [0], marker="^", color="green", linestyle="None", markersize=9,
               label="Anchor"),
        Line2D([0], [0], marker="o", color="blue", linestyle="None", markersize=8,
               label="Estimated tag"),
        Line2D([0], [0], color="gray", linestyle="--", linewidth=1,
               label="Range geometry"),
    ], loc="upper right", bbox_to_anchor=(0.98, 0.94))
    fig.subplots_adjust(left=0.02, right=0.95, bottom=0.10, top=0.90)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
    sock.bind((UDP_BIND_IP, UDP_PORT))
    sock.setblocking(False)

    print("Listening for ESP32 UDP telemetry on {}:{}".format(UDP_BIND_IP, UDP_PORT))
    print("Position mode: {}D".format(POSITION_DIMENSION))
    if POSITION_DIMENSION == 2:
        print("Fixed tag height: {:.3f} m".format(FIXED_TAG_Z))
    print("Rotate the 3D view with the mouse; close the plot window to exit.")

    anchor_positions = {}
    ranged_anchors = []
    previous_position = None
    current_solution = None
    trail = deque(maxlen=MAX_TRAIL_POINTS)
    last_sender = None
    last_valid_packet_time = None
    last_valid_payload = None
    valid_packets = 0
    malformed_packets = 0
    last_bad_packet_log = 0.0
    last_console_position_log = 0.0
    axes_initialized = False
    last_axis_signature = None

    try:
        while plt.fignum_exists(fig.number):
            received_new_snapshot = False

            for _ in range(100):
                try:
                    raw, sender = sock.recvfrom(SOCKET_BUFFER_BYTES)
                except BlockingIOError:
                    break
                except OSError:
                    break

                try:
                    payload = json.loads(raw.decode("utf-8"))
                    if not isinstance(payload, dict) or not isinstance(payload.get("anchors"), list):
                        raise ValueError("JSON has no anchors array")
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError):
                    malformed_packets += 1
                    now = time.monotonic()
                    if now - last_bad_packet_log > 2.0:
                        print("Ignoring invalid/incomplete UDP JSON datagram ({} bytes). ".format(len(raw))
                              + "Check that the ESP32 sends each snapshot as one datagram.")
                        last_bad_packet_log = now
                    continue

                new_positions = extract_positions(payload)
                if new_positions:
                    anchor_positions.update(new_positions)
                ranged_anchors = normalize_snapshot(payload)
                last_valid_payload = payload
                last_sender = sender
                last_valid_packet_time = time.monotonic()
                valid_packets += 1
                received_new_snapshot = True

            if received_new_snapshot:
                usable = ranged_anchors
                solution = estimate_position(usable, previous_position)
                if solution is not None:
                    previous_position = solution
                    current_solution = solution
                    if not trail or math.dist(tuple(trail[-1]), tuple(solution)) >= 0.005:
                        trail.append(tuple(solution))

                    now = time.monotonic()
                    if now - last_console_position_log >= 1.0:
                        rms = residual_rms(solution, usable)
                        print("Position: x={:.3f} m y={:.3f} m z={:.3f} m; "
                              "{} anchors; range residual RMS={:.3f} m".format(
                                  solution[0], solution[1], solution[2], len(usable), rms))
                        last_console_position_log = now

            ordered = [anchor_positions[key] for key in sorted(anchor_positions)]
            if ordered:
                anchor_scatter._offsets3d = (
                    [a["x"] for a in ordered],
                    [a["y"] for a in ordered],
                    [a["z"] for a in ordered],
                )
                for anchor in ordered:
                    anchor_id = anchor["id"]
                    text = "A{}\n({:.2f}, {:.2f}, {:.2f})".format(
                        anchor_id, anchor["x"], anchor["y"], anchor["z"])
                    if anchor_id not in anchor_texts:
                        anchor_texts[anchor_id] = ax.text(
                            anchor["x"], anchor["y"], anchor["z"] + 0.035,
                            text, fontsize=8, ha="left", va="bottom")
                    else:
                        label = anchor_texts[anchor_id]
                        label.set_position((anchor["x"], anchor["y"]))
                        label.set_3d_properties(anchor["z"] + 0.035, zdir="z")
                        label.set_text(text)

                axis_signature = tuple(
                    (a["id"], a["x"], a["y"], a["z"]) for a in ordered)
                if not axes_initialized or axis_signature != last_axis_signature:
                    set_equal_axis_limits(ax, anchor_positions, current_solution)
                    axes_initialized = True
                    last_axis_signature = axis_signature

            if current_solution is not None:
                tag_scatter._offsets3d = ([current_solution[0]],
                                           [current_solution[1]],
                                           [current_solution[2]])
                if trail:
                    trail_line.set_data_3d(
                        [point[0] for point in trail],
                        [point[1] for point in trail],
                        [point[2] for point in trail])
                tag_label = "TAG\nX={:.2f}  Y={:.2f}  Z={:.2f} m".format(*current_solution)
                if tag_text is None:
                    tag_text = ax.text(
                        current_solution[0], current_solution[1], current_solution[2] + 0.08,
                        tag_label, fontsize=9, color="blue", weight="bold")
                else:
                    tag_text.set_position((current_solution[0], current_solution[1]))
                    tag_text.set_3d_properties(current_solution[2] + 0.08, zdir="z")
                    tag_text.set_text(tag_label)

                if axes_initialized:
                    xlim, ylim, zlim = ax.get_xlim(), ax.get_ylim(), ax.get_zlim()
                    x, y, z = current_solution
                    if (x < xlim[0] or x > xlim[1] or y < ylim[0] or y > ylim[1]
                            or z < zlim[0] or z > zlim[1]):
                        set_equal_axis_limits(ax, anchor_positions, current_solution)

            if SHOW_RANGE_LINES and current_solution is not None:
                ranged_by_id = {a["id"]: a for a in ranged_anchors}
                for anchor_id, anchor in anchor_positions.items():
                    if anchor_id in ranged_by_id:
                        line = range_lines.get(anchor_id)
                        if line is None:
                            (line,) = ax.plot([], [], [], color="gray", linestyle="--",
                                              linewidth=0.9, alpha=0.45)
                            range_lines[anchor_id] = line
                        line.set_data_3d(
                            [current_solution[0], anchor["x"]],
                            [current_solution[1], anchor["y"]],
                            [current_solution[2], anchor["z"]])
                    elif anchor_id in range_lines:
                        range_lines[anchor_id].set_data_3d([], [], [])

            if last_valid_packet_time is None:
                age_text = "no valid packets yet"
            else:
                age = time.monotonic() - last_valid_packet_time
                age_text = "last packet {:.1f}s ago".format(age)

            if current_solution is None:
                position_text = "tag position: waiting for at least {} valid ranges".format(
                    4 if POSITION_DIMENSION == 3 else 3)
            elif ranged_anchors:
                rms = residual_rms(current_solution, ranged_anchors)
                position_text = (
                    "tag = ({:.3f}, {:.3f}, {:.3f}) m; ranges used = {}; residual RMS = {:.3f} m"
                    .format(current_solution[0], current_solution[1], current_solution[2],
                            len(ranged_anchors), rms))
            else:
                position_text = "tag position: latest range set unavailable"

            source_text = "{}:{}".format(*last_sender) if last_sender else "not yet received"
            status_text.set_text(
                "UDP source: {} | valid packets: {} | invalid datagrams: {} | {} | {}".format(
                    source_text, valid_packets, malformed_packets, age_text, position_text))

            fig.canvas.draw_idle()
            plt.pause(UI_REFRESH_SECONDS)

    except KeyboardInterrupt:
        print("Stopping 3D position display.")
    finally:
        sock.close()
        plt.close(fig)


if __name__ == "__main__":
    main()
