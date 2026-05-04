#!/usr/bin/env python3
"""
Two-vehicle acoustic coordination demo for HoloOcean.

The demo launches two underwater vehicles, moves them through a simple
separation profile, periodically sends MSG_REQX from beacon 0 to beacon 1,
and logs the MSG_RESPX response delay.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import holoocean  # noqa: E402

from lib.rover import Rover  # noqa: E402
from lib.scenario_builder import ScenarioConfig  # noqa: E402
from lib.sensors import Sensor  # noqa: E402
from lib.worlds import World  # noqa: E402


AGENT0 = "auv0"
AGENT1 = "auv1"
BEACON0 = 0
BEACON1 = 1
MSG_REQX = "MSG_REQX"
MSG_RESPX = "MSG_RESPX"

DEFAULT_SCENARIOS = (
    "Dam-Hovering",
    "SimpleUnderwater-Hovering",
    "OpenWater-Hovering",
)

DEFAULT_STARTS = {
    World.Dam: [31.5, 91.5, -37.0],
    World.SimpleUnderwater: [0.0, 0.0, -5.0],
    World.OpenWater: [35.0, -40.5, -292.5],
    World.FlatUnderwater: [0.0, 0.0, -40.0],
}

CSV_FIELDS = [
    "tick",
    "simulation_time",
    "sender_id",
    "receiver_id",
    "message_type_sent",
    "message_type_received",
    "send_time",
    "receive_time",
    "latency_seconds",
    "rover0_position",
    "rover1_position",
    "euclidean_distance",
    "payload",
    "received_raw_sensor_data",
    "send_tick",
    "send_rover0_position",
    "send_rover1_position",
    "send_euclidean_distance",
    "status",
    "response_azimuth",
    "response_elevation",
    "response_range",
    "response_depth",
    "decoded_payload",
]


@dataclass
class PendingRequest:
    seq: int
    send_tick: int
    send_time: float
    payload: str
    auv0_position: List[float]
    auv1_position: List[float]
    distance: float
    deadline_time: float
    max_distance_exceeded_at_send: bool


@dataclass
class AcousticPacket:
    msg_type: str
    from_sensor: int
    payload: Any
    raw: Any
    azimuth: Optional[float] = None
    elevation: Optional[float] = None
    range: Optional[float] = None
    depth: Optional[float] = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run a two-AUV HoloOcean MSG_REQX/MSG_RESPX acoustic modem demo."
    )
    parser.add_argument(
        "--scenario",
        action="append",
        help=(
            "Prebuilt scenario candidate to try first. May be repeated. "
            "Defaults to Dam-Hovering, then SimpleUnderwater-Hovering, then OpenWater-Hovering."
        ),
    )
    parser.add_argument("--agent-type", choices=("HoveringAUV", "BlueROV2"), default="HoveringAUV")
    parser.add_argument("--duration", type=float, default=120.0, help="Simulation duration in seconds.")
    parser.add_argument("--ticks-per-sec", type=int, default=30)
    parser.add_argument("--request-period", type=float, default=2.0)
    parser.add_argument("--timeout", type=float, default=8.0, help="MSG_RESPX timeout in seconds.")
    parser.add_argument("--max-distance", type=float, default=300.0)
    parser.add_argument("--max-separation", type=float, default=80.0)
    parser.add_argument("--distance-sigma", type=float, default=0.0)
    parser.add_argument("--check-visible", action="store_true")
    parser.add_argument(
        "--show-viewport",
        dest="show_viewport",
        action="store_true",
        default=True,
        help="Show the HoloOcean viewport. Enabled by default.",
    )
    parser.add_argument(
        "--no-viewport",
        dest="show_viewport",
        action="store_false",
        help="Run without the HoloOcean viewport.",
    )
    parser.add_argument(
        "--realtime",
        dest="realtime",
        action="store_true",
        default=True,
        help="Cap rendering at ticks_per_sec. Enabled by default so the vehicles are watchable.",
    )
    parser.add_argument(
        "--fast",
        dest="realtime",
        action="store_false",
        help="Run uncapped instead of real time.",
    )
    parser.add_argument(
        "--test-mode",
        action="store_true",
        help="Use a shorter MaxDistance and separate vehicles far enough to force timeouts.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "outputs" / "acoustic_demo",
        help="Directory for CSV logs and optional plots.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Build and print the scenario configuration without launching HoloOcean.",
    )

    args = parser.parse_args()
    if args.test_mode:
        if args.max_distance == parser.get_default("max_distance"):
            args.max_distance = 40.0
        if args.max_separation == parser.get_default("max_separation"):
            args.max_separation = 80.0
    return args


def json_safe(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, dict):
        return {str(key): json_safe(item) for key, item in value.items()}
    return value


def dumps_json(value: Any) -> str:
    return json.dumps(json_safe(value), sort_keys=True)


def decode_json_payload(payload: Any) -> Tuple[Optional[Any], Optional[str]]:
    if payload is None:
        return None, None
    if isinstance(payload, bytes):
        try:
            payload = payload.decode("utf-8")
        except UnicodeDecodeError as exc:
            return None, f"payload bytes are not UTF-8: {exc}"
    if isinstance(payload, str):
        try:
            return json.loads(payload), None
        except json.JSONDecodeError as exc:
            return None, f"payload is not valid JSON: {exc}"
    if isinstance(payload, (dict, list)):
        return payload, None
    return None, f"payload type {type(payload).__name__} is not JSON-decodable"


def select_base_scenario(candidates: Iterable[str]) -> Tuple[str, Dict[str, Any]]:
    errors = []
    for candidate in candidates:
        try:
            scenario = holoocean.get_scenario(candidate)
            return candidate, scenario
        except Exception as exc:
            if candidate in World.list_worlds():
                return candidate, {
                    "name": candidate,
                    "world": candidate,
                    "main_agent": AGENT0,
                    "agents": [
                        {
                            "agent_name": AGENT0,
                            "agent_type": "HoveringAUV",
                            "location": DEFAULT_STARTS.get(candidate, [0.0, 0.0, -5.0]),
                            "rotation": [0.0, 0.0, 0.0],
                            "control_scheme": 0,
                            "sensors": [],
                        }
                    ],
                }
            errors.append(f"{candidate}: {exc}")
    raise RuntimeError("No usable scenario found. Tried: " + "; ".join(errors))


def acoustic_sensor_suite(beacon_id: int, args: argparse.Namespace) -> List[Any]:
    return [
        Sensor.Location(socket="COM", Hz=args.ticks_per_sec),
        Sensor.Pose(socket="IMUSocket", Hz=args.ticks_per_sec),
        Sensor.Beacon(
            socket="BeaconSocket",
            Hz=args.ticks_per_sec,
            id=beacon_id,
            CheckVisible=args.check_visible,
            MaxDistance=args.max_distance,
            DistanceSigma=args.distance_sigma,
        ),
    ]


def build_agent(
    agent_type: str,
    name: str,
    location: List[float],
    rotation: List[float],
    beacon_id: int,
    args: argparse.Namespace,
):
    sensors = acoustic_sensor_suite(beacon_id, args)
    if agent_type == "BlueROV2":
        return Rover.BlueROV2(
            name=name,
            location=location,
            rotation=rotation,
            control_scheme=1,
            sensors=sensors,
        )
    return Rover.HoveringAUV(
        name=name,
        location=location,
        rotation=rotation,
        control_scheme=1,
        sensors=sensors,
    )


def build_demo_scenario(args: argparse.Namespace) -> Tuple[str, Dict[str, Any], np.ndarray]:
    candidates = tuple(args.scenario) if args.scenario else DEFAULT_SCENARIOS
    selected_name, base = select_base_scenario(candidates)
    world = base.get("world", World.Dam)
    base_agent = (base.get("agents") or [{}])[0]
    center = np.array(base_agent.get("location") or DEFAULT_STARTS.get(world, [0.0, 0.0, -5.0]), dtype=float)
    rotation = list(base_agent.get("rotation") or [0.0, 0.0, 0.0])
    initial_separation = 3.0

    auv0_start = (center + np.array([-initial_separation / 2.0, 0.0, 0.0])).tolist()
    auv1_start = (center + np.array([initial_separation / 2.0, 0.0, 0.0])).tolist()

    scenario = (
        ScenarioConfig(name="TwoAUVAcousticCoordination")
        .set_package("Ocean")
        .set_world(world)
        .set_main_agent(AGENT0)
        .add_agent(build_agent(args.agent_type, AGENT0, auv0_start, rotation, BEACON0, args))
        .add_agent(build_agent(args.agent_type, AGENT1, auv1_start, rotation, BEACON1, args))
    )

    if "env_min" in base and "env_max" in base:
        scenario.set_env_bounds(base["env_min"], base["env_max"])
    if "octree_min" in base and "octree_max" in base:
        scenario.set_octree(base["octree_min"], base["octree_max"])

    scenario_dict = scenario.to_dict()
    scenario_dict["ticks_per_sec"] = args.ticks_per_sec
    scenario_dict["frames_per_sec"] = args.ticks_per_sec if args.realtime else False
    return selected_name, scenario_dict, center


def extract_agent_state(state: Dict[str, Any], agent_name: str) -> Dict[str, Any]:
    agent_state = state.get(agent_name)
    if not isinstance(agent_state, dict):
        raise RuntimeError(f"sensor state for agent {agent_name!r} was not found")
    return agent_state


def extract_position(agent_state: Dict[str, Any], agent_name: str) -> List[float]:
    location = agent_state.get("LocationSensor")
    if location is not None:
        values = np.asarray(location, dtype=float).reshape(-1)
        if values.size >= 3:
            return values[:3].tolist()

    pose = agent_state.get("PoseSensor")
    if pose is not None:
        values = np.asarray(pose, dtype=float)
        if values.shape == (4, 4):
            return values[:3, 3].tolist()
        values = values.reshape(-1)
        if values.size >= 3:
            return values[:3].tolist()

    raise RuntimeError(f"LocationSensor/PoseSensor data not found for {agent_name}")


def euclidean_distance(position0: List[float], position1: List[float]) -> float:
    return float(np.linalg.norm(np.asarray(position0, dtype=float) - np.asarray(position1, dtype=float)))


def parse_acoustic_packet(raw: Any) -> Optional[AcousticPacket]:
    if raw is None:
        return None
    packet = json_safe(raw)
    if not isinstance(packet, list) or len(packet) < 3:
        raise RuntimeError(f"unexpected AcousticBeaconSensor data: {packet!r}")

    msg_type = str(packet[0])
    from_sensor = int(packet[1])
    payload = packet[2]
    parsed = AcousticPacket(msg_type=msg_type, from_sensor=from_sensor, payload=payload, raw=packet)

    try:
        if msg_type in {"OWAYU", "MSG_REQU"} and len(packet) >= 5:
            parsed.azimuth = float(packet[3])
            parsed.elevation = float(packet[4])
        elif msg_type == "MSG_RESPU" and len(packet) >= 6:
            parsed.azimuth = float(packet[3])
            parsed.elevation = float(packet[4])
            parsed.range = float(packet[5])
        elif msg_type == MSG_REQX and len(packet) >= 6:
            parsed.azimuth = float(packet[3])
            parsed.elevation = float(packet[4])
            parsed.depth = float(packet[5])
        elif msg_type == MSG_RESPX and len(packet) >= 7:
            parsed.azimuth = float(packet[3])
            parsed.elevation = float(packet[4])
            parsed.range = float(packet[5])
            parsed.depth = float(packet[6])
    except (TypeError, ValueError) as exc:
        raise RuntimeError(f"could not parse acoustic geometry from {packet!r}: {exc}") from exc

    return parsed


def separation_at_time(sim_time: float, args: argparse.Namespace) -> float:
    phase1 = min(5.0, args.duration * 0.2)
    phase2 = max(1.0, args.duration * 0.55)
    initial = 3.0
    max_sep = max(initial, args.max_separation)
    final_sep = max(initial, min(max_sep, args.max_separation * 0.35))

    if sim_time <= phase1:
        return initial
    if sim_time <= phase1 + phase2:
        alpha = (sim_time - phase1) / phase2
        return initial + alpha * (max_sep - initial)

    remaining = max(1.0, args.duration - phase1 - phase2)
    alpha = min(1.0, (sim_time - phase1 - phase2) / remaining)
    return max_sep + alpha * (final_sep - max_sep)


def command_targets(center: np.ndarray, sim_time: float, args: argparse.Namespace) -> Tuple[np.ndarray, np.ndarray]:
    separation = separation_at_time(sim_time, args)
    target0 = center + np.array([-separation / 2.0, 0.0, 0.0])
    target1 = center + np.array([separation / 2.0, 0.0, 0.0])
    yaw = 0.0
    cmd0 = np.array([target0[0], target0[1], target0[2], 0.0, 0.0, yaw], dtype=np.float32)
    cmd1 = np.array([target1[0], target1[1], target1[2], 0.0, 0.0, yaw], dtype=np.float32)
    return cmd0, cmd1


def open_csv(output_dir: Path) -> Tuple[Path, Any, csv.DictWriter]:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / f"two_rover_acoustic_coordination_{timestamp}.csv"
    handle = csv_path.open("w", newline="", encoding="utf-8")
    writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
    writer.writeheader()
    return csv_path, handle, writer


def response_row(
    pending: PendingRequest,
    packet: AcousticPacket,
    tick: int,
    sim_time: float,
    auv0_position: List[float],
    auv1_position: List[float],
) -> Dict[str, Any]:
    receive_distance = euclidean_distance(auv0_position, auv1_position)
    decoded_payload, decode_error = decode_json_payload(packet.payload)
    status_parts = ["received"]
    if decode_error:
        status_parts.append(decode_error)

    return {
        "tick": tick,
        "simulation_time": sim_time,
        "sender_id": BEACON0,
        "receiver_id": BEACON1,
        "message_type_sent": MSG_REQX,
        "message_type_received": packet.msg_type,
        "send_time": pending.send_time,
        "receive_time": sim_time,
        "latency_seconds": sim_time - pending.send_time,
        "rover0_position": dumps_json(auv0_position),
        "rover1_position": dumps_json(auv1_position),
        "euclidean_distance": receive_distance,
        "payload": pending.payload,
        "received_raw_sensor_data": dumps_json(packet.raw),
        "send_tick": pending.send_tick,
        "send_rover0_position": dumps_json(pending.auv0_position),
        "send_rover1_position": dumps_json(pending.auv1_position),
        "send_euclidean_distance": pending.distance,
        "status": "; ".join(status_parts),
        "response_azimuth": packet.azimuth,
        "response_elevation": packet.elevation,
        "response_range": packet.range,
        "response_depth": packet.depth,
        "decoded_payload": dumps_json(decoded_payload) if decoded_payload is not None else "",
    }


def timeout_row(
    pending: PendingRequest,
    tick: int,
    sim_time: float,
    auv0_position: List[float],
    auv1_position: List[float],
) -> Dict[str, Any]:
    receive_distance = euclidean_distance(auv0_position, auv1_position)
    reason = "timeout waiting for MSG_RESPX"
    if pending.max_distance_exceeded_at_send:
        reason += "; true distance exceeded configured MaxDistance at send"
    return {
        "tick": tick,
        "simulation_time": sim_time,
        "sender_id": BEACON0,
        "receiver_id": BEACON1,
        "message_type_sent": MSG_REQX,
        "message_type_received": "TIMEOUT",
        "send_time": pending.send_time,
        "receive_time": "",
        "latency_seconds": "",
        "rover0_position": dumps_json(auv0_position),
        "rover1_position": dumps_json(auv1_position),
        "euclidean_distance": receive_distance,
        "payload": pending.payload,
        "received_raw_sensor_data": "",
        "send_tick": pending.send_tick,
        "send_rover0_position": dumps_json(pending.auv0_position),
        "send_rover1_position": dumps_json(pending.auv1_position),
        "send_euclidean_distance": pending.distance,
        "status": reason,
        "response_azimuth": "",
        "response_elevation": "",
        "response_range": "",
        "response_depth": "",
        "decoded_payload": "",
    }


def save_plots(
    output_dir: Path,
    distance_history: List[Tuple[float, float]],
    latency_history: List[Tuple[float, float, float]],
) -> List[Path]:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as exc:
        print(f"matplotlib is not available; skipping plots: {exc}")
        return []

    saved = []
    if distance_history:
        times, distances = zip(*distance_history)
        fig, ax = plt.subplots(figsize=(8, 4))
        ax.plot(times, distances)
        ax.set_xlabel("simulation time [s]")
        ax.set_ylabel("vehicle distance [m]")
        ax.set_title("Vehicle distance over time")
        ax.grid(True, alpha=0.3)
        path = output_dir / "vehicle_distance_over_time.png"
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        saved.append(path)

    if latency_history:
        receive_times, latencies, distances = zip(*latency_history)

        fig, ax = plt.subplots(figsize=(8, 4))
        ax.plot(receive_times, latencies, marker="o")
        ax.set_xlabel("simulation time [s]")
        ax.set_ylabel("measured message delay [s]")
        ax.set_title("MSG_REQX to MSG_RESPX delay over time")
        ax.grid(True, alpha=0.3)
        path = output_dir / "latency_over_time.png"
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        saved.append(path)

        fig, ax = plt.subplots(figsize=(8, 4))
        ax.scatter(distances, latencies)
        ax.set_xlabel("vehicle distance [m]")
        ax.set_ylabel("measured message delay [s]")
        ax.set_title("Measured delay versus distance")
        ax.grid(True, alpha=0.3)
        path = output_dir / "latency_vs_distance.png"
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        saved.append(path)

    return saved


def validate_environment(env: Any) -> None:
    for agent_name in (AGENT0, AGENT1):
        if agent_name not in env.agents:
            raise RuntimeError(f"agent {agent_name!r} was not spawned")

    beacon_ids = set(env.beacons_id)
    missing = {BEACON0, BEACON1} - beacon_ids
    if missing:
        raise RuntimeError(f"AcousticBeaconSensor IDs missing from environment: {sorted(missing)}")


def run_demo(args: argparse.Namespace) -> None:
    selected_scenario, scenario_dict, center = build_demo_scenario(args)
    print(f"HoloOcean version: {getattr(holoocean, '__version__', 'unknown')}")
    print(f"Selected base scenario: {selected_scenario}")
    print(f"World: {scenario_dict['world']}; agent_type: {args.agent_type}")
    print(f"Acoustic MaxDistance: {args.max_distance} m; CheckVisible: {args.check_visible}")

    if args.dry_run:
        print(dumps_json(scenario_dict))
        return

    csv_path, csv_handle, writer = open_csv(args.output_dir)
    print(f"Writing CSV log to: {csv_path}")

    distance_history: List[Tuple[float, float]] = []
    latency_history: List[Tuple[float, float, float]] = []
    pending: Optional[PendingRequest] = None
    next_request_time = 0.5
    seq = 0
    total_ticks = max(1, int(args.duration * args.ticks_per_sec))

    try:
        with holoocean.make(
            scenario_cfg=scenario_dict,
            show_viewport=args.show_viewport,
            ticks_per_sec=args.ticks_per_sec,
            frames_per_sec=args.ticks_per_sec if args.realtime else False,
        ) as env:
            validate_environment(env)
            state = env.tick()
            tick_count = 1

            for _ in range(total_ticks):
                sim_time = tick_count / args.ticks_per_sec
                agent0_state = extract_agent_state(state, AGENT0)
                agent1_state = extract_agent_state(state, AGENT1)
                auv0_position = extract_position(agent0_state, AGENT0)
                auv1_position = extract_position(agent1_state, AGENT1)
                distance = euclidean_distance(auv0_position, auv1_position)
                distance_history.append((sim_time, distance))

                cmd0, cmd1 = command_targets(center, sim_time, args)
                env.act(AGENT0, cmd0)
                env.act(AGENT1, cmd1)

                if pending is None and sim_time >= next_request_time:
                    payload_dict = {
                        "seq": seq,
                        "sender": AGENT0,
                        "receiver": AGENT1,
                        "send_time": sim_time,
                        "sender_position": auv0_position,
                        "note": "MSG_REQX acoustic ranging demo",
                    }
                    payload = json.dumps(payload_dict, sort_keys=True)
                    exceeded = distance > args.max_distance
                    if exceeded:
                        print(
                            f"[send warning] tick={tick_count} t={sim_time:.2f}s "
                            f"distance={distance:.2f}m exceeds MaxDistance={args.max_distance:.2f}m"
                        )
                    env.send_acoustic_message(BEACON0, BEACON1, MSG_REQX, payload)
                    pending = PendingRequest(
                        seq=seq,
                        send_tick=tick_count,
                        send_time=sim_time,
                        payload=payload,
                        auv0_position=auv0_position,
                        auv1_position=auv1_position,
                        distance=distance,
                        deadline_time=sim_time + args.timeout,
                        max_distance_exceeded_at_send=exceeded,
                    )
                    print(
                        f"[send] tick={tick_count} t={sim_time:.2f}s seq={seq} "
                        f"{MSG_REQX} {BEACON0}->{BEACON1} distance={distance:.2f}m"
                    )
                    seq += 1
                    next_request_time = sim_time + args.request_period

                state = env.tick()
                tick_count += 1
                sim_time = tick_count / args.ticks_per_sec

                agent0_state = extract_agent_state(state, AGENT0)
                agent1_state = extract_agent_state(state, AGENT1)
                auv0_position = extract_position(agent0_state, AGENT0)
                auv1_position = extract_position(agent1_state, AGENT1)

                for agent_name, agent_state in ((AGENT1, agent1_state), (AGENT0, agent0_state)):
                    raw = agent_state.get("AcousticBeaconSensor")
                    if raw is None:
                        continue
                    packet = parse_acoustic_packet(raw)
                    if packet is None:
                        continue

                    decoded_payload, decode_error = decode_json_payload(packet.payload)
                    if packet.msg_type == MSG_REQX:
                        seq_text = ""
                        if isinstance(decoded_payload, dict) and "seq" in decoded_payload:
                            seq_text = f" seq={decoded_payload['seq']}"
                        if decode_error:
                            seq_text = f" payload_decode_error={decode_error}"
                        print(
                            f"[receive] tick={tick_count} t={sim_time:.2f}s {agent_name} "
                            f"received {packet.msg_type} from beacon {packet.from_sensor}{seq_text}"
                        )
                    elif packet.msg_type == MSG_RESPX and agent_name == AGENT0 and pending is not None:
                        row = response_row(pending, packet, tick_count, sim_time, auv0_position, auv1_position)
                        writer.writerow(row)
                        csv_handle.flush()
                        latency = float(row["latency_seconds"])
                        receive_distance = float(row["euclidean_distance"])
                        latency_history.append((sim_time, latency, receive_distance))
                        print(
                            f"[response] tick={tick_count} t={sim_time:.2f}s seq={pending.seq} "
                            f"delay={latency:.3f}s distance={receive_distance:.2f}m "
                            f"modem_range={packet.range}"
                        )
                        pending = None
                    else:
                        print(
                            f"[receive] tick={tick_count} t={sim_time:.2f}s {agent_name} "
                            f"received {packet.msg_type} from beacon {packet.from_sensor}: {dumps_json(packet.raw)}"
                        )

                if pending is not None and sim_time >= pending.deadline_time:
                    row = timeout_row(pending, tick_count, sim_time, auv0_position, auv1_position)
                    writer.writerow(row)
                    csv_handle.flush()
                    print(
                        f"[timeout] tick={tick_count} t={sim_time:.2f}s seq={pending.seq} "
                        f"no {MSG_RESPX} after {args.timeout:.2f}s"
                    )
                    pending = None

    finally:
        csv_handle.close()

    saved_plots = save_plots(args.output_dir, distance_history, latency_history)
    if saved_plots:
        print("Saved plots:")
        for path in saved_plots:
            print(f"  {path}")
    print(f"Done. CSV log: {csv_path}")


def main() -> int:
    args = parse_args()
    try:
        run_demo(args)
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
