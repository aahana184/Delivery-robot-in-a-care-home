"""Run matched Gazebo/Nav2 delivery experiments in the sourced Jazzy workspace.

One command runs one pair (a fixed_order leg and an adaptive leg with the same
settings). Give several scenarios or seeds (such as --seeds 1-5) to run a batch:
every scenario for each seed, one pair after another, carrying on after a failed
pair. experiments/outputs/batch-<id>.jsonl records how each pair ended.
"""
import argparse
import csv
import json
import os
import re
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree
from uuid import uuid4

from experiments.metrics import pair_settings
from experiments.scenario_input import PACKAGE, git_provenance, load

ROOT = Path(__file__).resolve().parents[1]
OUTPUTS = ROOT / "experiments/outputs"
SCENARIOS = ("s1", "s2", "s3", "s4", "s5", "s6")
TERMINAL = {"DELIVERED", "FAILED", "CANCELLED", "REJECTED"}


# Allow the admission timer, Nav2 cancellation and terminal status to settle.
TERMINAL_GRACE_S = 15
# S3: look for the trolley every 2 s of run time after its scheduled removal.
GZ_POLL_S = 2
# S3: end the leg only after this many failed `gz model --list` calls in a row.
GZ_FAILURE_LIMIT = 5


def trolley_present():
    result = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=10)
    models = {line.strip()[2:].strip() for line in result.stdout.splitlines()
              if line.strip().startswith("- ")}
    if result.returncode or "carehome_robot" not in models:
        raise RuntimeError(f"Could not verify Gazebo model list: {result.stderr.strip() or result.stdout.strip()}")
    return "doorway_trolley" in models


class TrolleyWatch:
    """Check whether the S3 doorway trolley is still in Gazebo.

    A failed or slow `gz model --list` call (an error, an odd model list or the
    10 s timeout) gives the answer "unknown" (None) instead of ending the leg; the
    next poll simply asks again. Only GZ_FAILURE_LIMIT failed calls in a row end
    the leg, so one slow call cannot throw away a long S3 run.
    """

    def __init__(self, check=None, limit=GZ_FAILURE_LIMIT, period_s=GZ_POLL_S):
        self.check = check or trolley_present
        self.limit = limit
        self.period_s = period_s
        self.next_check_at = None  # run time of the next poll; None means no poll is due
        self.failures_in_a_row = 0
        self.failed_checks = 0  # every failed call in this leg, saved in the manifest
        self.last_error = None

    def present(self):
        """True if the trolley is there, False if it is gone, None if gz did not answer."""
        try:
            answer = self.check()
        except (RuntimeError, OSError, subprocess.SubprocessError) as error:
            self.failures_in_a_row += 1
            self.failed_checks += 1
            self.last_error = f"{type(error).__name__}: {error}"
            if self.failures_in_a_row >= self.limit:
                raise RuntimeError(f"gz model --list failed {self.failures_in_a_row} times in a row; "
                                   f"last error: {self.last_error}") from error
            return None
        self.failures_in_a_row = 0
        return answer

    def poll(self, now):
        """Check once a poll is due; return the run time the trolley was first seen gone, else None.

        now() gives the current run time. After a "still there" or "unknown" answer
        the next poll is due period_s later; after "gone" no more polls are due.
        """
        if self.next_check_at is None or now() < self.next_check_at:
            return None
        if self.present() is False:
            self.next_check_at = None
            return now()
        self.next_check_at = now() + self.period_s
        return None

    def wait_for_answer(self, pause):
        """Ask until gz answers True or False, calling pause() after each failed call."""
        while True:
            answer = self.present()
            if answer is not None:
                return answer
            pause()


def read_people(path):
    """The S2 people walker's latest summary (see people_walker.py), or None."""
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def check_people(summary, run_id):
    """Raise unless the S2 people walked for this run with almost no failed updates."""
    if not summary or summary.get("run_id") != run_id or summary.get("walking_since_run_s") is None:
        raise RuntimeError(f"The S2 people did not walk during run {run_id}: {summary}")
    if summary["failed_while_walking"] > 0.01 * max(1, summary["updates_while_walking"]):
        raise RuntimeError(f"Too many failed S2 people updates: {summary['failed_while_walking']} of "
                           f"{summary['updates_while_walking']} ({summary.get('last_error')})")
    return summary


def read_run_start(path, run_id, mode):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            event = json.loads(line)
            if (event["run_id"] == run_id and event["source"] == "task_manager"
                    and event["event_type"] == "run_started"):
                if event["details"]["policy_config"]["mode"] != mode:
                    raise RuntimeError(f"Unexpected scheduling policy in {path}")
                return event
    raise RuntimeError(f"Missing run_started for {run_id} in {path}")


def verify_pair(root):
    legs = []
    for mode in ("fixed_order", "adaptive"):
        paths = list((root / mode).glob("run-*/manifest.json"))
        if len(paths) != 1:
            raise RuntimeError(f"Expected one {mode} run manifest in {root}")
        leg = json.loads(paths[0].read_text(encoding="utf-8"))
        policy = leg["policy"]
        if policy.get("mode") != mode or not policy.get("enforce_adaptive_attempt_timeout"):
            raise RuntimeError(f"Unexpected paired policy configuration in {paths[0]}")
        # experiments.metrics applies the same check, so a pair rejected here never
        # counts in paired_differences.csv (its runs stay in summary.csv and aggregate.csv).
        legs.append(pair_settings(leg))
    for key in legs[0]:
        if legs[0][key] != legs[1][key]:
            raise RuntimeError(f"Paired Gazebo runs have different {key}")


def run_single():
    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from carehome_interfaces.msg import DeliveryStatus, NavigationOwnership
    from carehome_interfaces.srv import SetDeliveryReadiness
    from carehome_navigation.navigate_to_room import RoomNavigator
    from carehome_task_manager.request_sender import durable_qos
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.time import Time
    from std_srvs.srv import Trigger

    name = os.environ["PAIR_SCENARIO"]
    data, requests = load(name)
    ids = {r.request_id for r in requests}
    mode = os.environ["PAIR_MODE"]
    pair_id = os.environ["PAIR_ID"]
    logs = Path(os.environ["CAREHOME_LOG_DIR"])
    rclpy.init()
    node = RoomNavigator("navigate_to_pose")
    owners = []
    states = {}
    first_status_at = {}
    delivered_at = {}
    def on_owner(message):
        owners[:] = [message]

    def on_status(message):
        if owners and message.run_id == owners[0].run_id and message.request_id in ids:
            states[message.request_id] = message.state
            if message.state == "DELIVERED":
                delivered_at.setdefault(message.request_id, message.timestamp)
            first_status_at.setdefault(message.request_id, message.timestamp)

    node.create_subscription(NavigationOwnership, "delivery/ownership", on_owner, durable_qos(1))
    node.create_subscription(DeliveryStatus, "delivery/status", on_status, durable_qos(100))
    service = node.create_client(SetDeliveryReadiness, "delivery/set_readiness")
    sender = None
    try:
        node.wait_ready("navigate_to_pose", 180)
        node.spin_until(lambda: owners and service.service_is_ready()
                        and node.count_publishers("delivery/blockage"), 60, "delivery stack")
        owner = owners[0]
        if owner.ready or not owner.quiescent:
            raise RuntimeError("Expected a fresh delivery stack")
        files = list(logs.glob("run-*/events.jsonl"))
        if len(files) != 1:
            raise RuntimeError("Expected one persistent task-manager log in " + str(logs))
        first = read_run_start(files[0], owner.run_id, mode)
        if not first["details"]["policy_config"].get("enforce_adaptive_attempt_timeout"):
            raise RuntimeError("The running stack must enable the shared attempt timeout for paired runs")
        scenario_file = ROOT / PACKAGE / "config/scenarios" / (name + ".json")
        sender_executable = Path(get_package_prefix("carehome_task_manager")) / "lib/carehome_task_manager/request_sender"
        sender = subprocess.Popen([str(sender_executable),
                                   "--ros-args", "-p", "use_sim_time:=true",
                                   "-p", f"scenario_file:={scenario_file}", "-p", "exit_when_done:=true"])
        node.spin_until(lambda: node.count_publishers("delivery/requests") > 0,
                        45, "scenario sender")
        origin = Time.from_msg(owner.clock_origin)
        def now():
            return (node.get_clock().now().nanoseconds - origin.nanoseconds) / 1e9

        detector = AsyncParameterClient(node, "blockage_detector")
        node.spin_until(detector.services_are_ready, 15, "blockage detector parameters")
        names = ["period_s", "validity_s", "no_progress_s", "progress_epsilon_m",
                 "stale_feedback_s", "detour_ratio", "detour_margin_m", "near_m",
                 "retreat_m", "clock_margin_s"]
        params = detector.get_parameters(names)
        node.spin_until(params.done, 10, "detector configuration")
        detector_config = {name: value.double_value for name, value in zip(names, params.result().values)}
        versions = {pkg: ElementTree.parse(Path(get_package_share_directory(pkg)) / "package.xml")
                    .findtext("version") for pkg in ("rclpy", "nav2_bt_navigator", "slam_toolbox", "gz_sim_vendor")}
        log_health = node.create_client(Trigger, "delivery/experiment_log_status")
        node.spin_until(log_health.service_is_ready, 10, "experiment logger status")
        people_file = logs / "people.json"
        if data["world"] == "care_home_people":
            node.spin_until(lambda: (read_people(people_file) or {}).get("placed"), 60, "S2 people walker")
        clear_after = data.get("trolley_clear_after_s")
        watch = TrolleyWatch() if clear_after is not None else None

        def pause():
            # Keep ROS callbacks running while waiting to ask gz again.
            until = time.monotonic() + GZ_POLL_S
            node.spin_until(lambda: time.monotonic() >= until, GZ_POLL_S + 5, "the next gz model check")

        if watch is not None and not watch.wait_for_answer(pause):
            raise RuntimeError("Expected the S3 doorway trolley before the readiness grant")
        grant = SetDeliveryReadiness.Request()
        g = grant.readiness
        g.run_id = owner.run_id
        g.timestamp = max(0.0, now() - 0.2)
        g.phase, g.owner, g.ready = "DELIVERING", "DELIVERY", True
        g.ownership_id = "pair-" + uuid4().hex
        g.map_session_id = "carehome-fresh-slam"
        g.reason = "paired delivery experiment"
        future = service.call_async(grant)
        node.spin_until(future.done, 30, "readiness grant")
        response = future.result()
        if not response.accepted:
            raise RuntimeError(response.reason)
        start = response.timestamp
        limit = max(r.created_at for r in requests) + data["request_timeout_s"] + TERMINAL_GRACE_S
        manifest_path = files[0].with_name("manifest.json")
        manifest = dict(pair_id=pair_id, run_id=owner.run_id, scenario=name, world=data["world"],
                        robot=os.environ["PAIR_ROBOT"], doorway_look_first=os.environ["PAIR_LOOK_FIRST"] == "true",
                        trolley_clear_after_s=clear_after, terminal_grace_s=TERMINAL_GRACE_S,
                        backend="gazebo_nav2", policy=first["details"]["policy_config"],
                        started_at=first["timestamp"], ready_at=start,
                        limit_seconds=start + limit - first["timestamp"], requests=data["requests"],
                        stop_reason="running")
        manifest.update(seed=int(os.environ["CAREHOME_GZ_SEED"]), detector=detector_config,
                        tool_versions=versions, ros_distro=os.environ.get("ROS_DISTRO"),
                        **git_provenance(ROOT),
                        rendering=os.environ.get("CAREHOME_GZ_RENDERING", "egl"))
        def save(reason):
            manifest["first_status_after_ready_s"] = {key: t - start for key, t in first_status_at.items()}
            if watch is not None:
                manifest.update(trolley_check_failures=watch.failed_checks,
                                trolley_check_last_error=watch.last_error)
            manifest.update(stop_reason=reason, stopped_at=now(), final_states=states)
            manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        save("running")
        if watch is not None:
            watch.next_check_at = start + clear_after
        def finished():
            absent_at = watch.poll(now) if watch is not None else None
            if absent_at is not None:
                manifest["trolley_absent_at"] = absent_at
            if owners[0].run_id != owner.run_id:
                raise RuntimeError("Delivery stack restarted during the pair")
            sender_status = sender.poll()
            if sender_status not in (None, 0):
                raise RuntimeError(f"Scenario sender exited with status {sender_status}")
            if "ADMISSION_REJECTED" in states.values():
                raise RuntimeError(f"A scenario request was rejected at admission: {states}")
            return (sender_status == 0 and ids == states.keys() and all(s in TERMINAL for s in states.values())
                    or now() - start >= limit)
        try:
            node.spin_until(finished, max(600, limit * 4), "scenario completion")
            if ids != states.keys():
                raise RuntimeError(f"Missing scenario requests: {sorted(ids - states.keys())}")
            status = log_health.call_async(Trigger.Request())
            node.spin_until(status.done, 10, "final experiment log status")
            if not status.result().success:
                manifest["logging_error"] = status.result().message
                raise RuntimeError(f"Incomplete experiment log: {manifest['logging_error']}")
            if data["world"] == "care_home_people":
                manifest["people"] = check_people(read_people(people_file), owner.run_id)
            if clear_after is not None:
                if ("trolley_absent_at" not in manifest and sender.poll() == 0
                        and not watch.wait_for_answer(pause)):
                    # Every request can finish before the removal; the sender then exits
                    # between two 2 s checks, so look once more instead of discarding the leg.
                    manifest["trolley_absent_at"] = now()
                    manifest["trolley_absence_confirmed_after_finish"] = True
                if "trolley_absent_at" not in manifest or sender.poll() != 0:
                    raise RuntimeError("S3 ended without confirmed trolley removal and sender completion")
                manifest["room_2_delivered_after_removal"] = {
                    r.request_id: delivered_at.get(r.request_id, -1) >= manifest["trolley_absent_at"]
                    for r in requests if r.destination_id == "room_2"}
        except BaseException:
            save("aborted")
            raise
        save("all_requests_terminal" if all(s in TERMINAL for s in states.values()) else "run_limit")
        print(f"{mode}: {manifest_path}", flush=True)
    finally:
        if sender is not None and sender.poll() is None:
            sender.terminate()
            try:
                sender.wait(10)
            except subprocess.TimeoutExpired:
                sender.kill()
                sender.wait()
        node.destroy_node()
        rclpy.shutdown()


def seed_range(text):
    """One --seeds item: a seed such as 3, or a range such as 1-5 (both ends included)."""
    match = re.fullmatch(r"(\d+)(?:-(\d+))?", text.strip())
    if not match:
        raise argparse.ArgumentTypeError(f"{text!r} is not a seed (such as 3) or a seed range (such as 1-5)")
    first = int(match[1])
    last = int(match[2]) if match[2] is not None else first
    if last < first:
        raise argparse.ArgumentTypeError(f"seed range {text!r} must go from low to high")
    return list(range(first, last + 1))


def parse_args(argv=None):
    """Read the command line. args.pairs lists (seed, scenario) in the order they run."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", nargs="+", choices=SCENARIOS, default=["s1"],
                        help="one or more scenarios (default s1)")
    parser.add_argument("--doorway-look-first", action=argparse.BooleanOptionalAction, default=None,
                        help="use the doorway navigation behaviour tree (default on for S3)")
    seeds = parser.add_mutually_exclusive_group()
    # No default here: argparse could not tell "--seed 1 --seeds 2" apart from "--seeds 2".
    seeds.add_argument("--seed", type=int, help="Gazebo seed for one pair (default 1)")
    seeds.add_argument("--seeds", nargs="+", type=seed_range, metavar="SEED",
                       help="several seeds, such as 1 2 3 or the range 1-5")
    parser.add_argument("--single", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.seeds:
        args.seeds = [seed for group in args.seeds for seed in group]
    else:
        args.seeds = [1 if args.seed is None else args.seed]
    for option, values in (("--scenario", args.scenario), ("--seeds", args.seeds)):
        repeated = sorted(value for value, count in Counter(values).items() if count > 1)
        if repeated:
            parser.error(f"{option} lists {', '.join(map(str, repeated))} more than once")
    # All scenarios for the first seed, then all for the next seed, and so on, so
    # a batch stopped early still has every scenario for the seeds it finished.
    args.pairs = [(seed, scenario) for seed in args.seeds for scenario in args.scenario]
    return parser, args


def look_first_for(scenario, doorway_look_first):
    """The doorway behaviour tree setting for a scenario: on for S3 unless the option says otherwise."""
    return scenario == "s3" if doorway_look_first is None else doorway_look_first


def run_pair(scenario, data, seed, robot, doorway_look_first=None, *, pair_id=None,
             on_stage=lambda stage: None):
    """Run the fixed_order and adaptive legs of one pair, check they match and summarise them.

    on_stage(name) is called before each step: fixed_order, adaptive, verify, metrics.
    Any failure raises, as a single pair always has. Returns the pair folder.
    """
    look_first_arg = str(look_first_for(scenario, doorway_look_first)).lower()
    pair_id = pair_id or uuid4().hex
    root = OUTPUTS / ("pair-" + pair_id)
    root.mkdir(parents=True)
    print(f"Gazebo pair: {root}", flush=True)
    for mode in ("fixed_order", "adaptive"):
        on_stage(mode)
        logs = root / mode
        logs.mkdir()
        env = dict(os.environ, CAREHOME_GZ_SEED=str(seed), PAIR_ID=pair_id, PAIR_MODE=mode, PAIR_SCENARIO=scenario,
                   PAIR_ROBOT=robot, PAIR_LOOK_FIRST=look_first_arg, CAREHOME_ROBOT=robot,
                   CAREHOME_LOG_DIR=str(logs), WORLD=data["world"], CHECK="paired_delivery_experiment",
                   LAUNCH="delivery_navigation.launch.py",
                   LAUNCH_ARGS=(f"policy_mode:={mode} request_timeout_s:={float(data['request_timeout_s'])} "
                                f"robot:={robot} doorway_look_first:={look_first_arg} enforce_adaptive_attempt_timeout:=true"))
        subprocess.run(["bash", "simulation/verify_navigation.sh"], env=env, cwd=ROOT, check=True)
    on_stage("verify")
    verify_pair(root)
    on_stage("metrics")
    subprocess.run([sys.executable, "-m", "experiments.metrics", "--input", str(root),
                    "--output", str(root)], cwd=ROOT, check=True)
    # Metrics leaves a run it cannot use out and still exits 0, so check its list too.
    left_out = excluded_runs(root)
    if left_out:
        raise RuntimeError("metrics left out " + "; ".join(
            f"{row['policy'] or row['folder']} run: {row['reason']}" for row in left_out))
    return root


def excluded_runs(root):
    """Rows of the pair's excluded_runs.csv; empty if metrics wrote none."""
    path = root / "excluded_runs.csv"
    if not path.exists():
        return []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def run_batch(pairs, scenarios, robot, doorway_look_first=None, *, run=run_pair):
    """Run one pair per (seed, scenario) in the given order and carry on after a failed pair.

    Each pair adds one JSON line to experiments/outputs/batch-<id>.jsonl as soon as
    it ends: scenario, seed, pair folder, status (ok, failed or interrupted), the
    step it failed in and the error. Ctrl-C saves the current pair as interrupted
    and stops the batch. Returns the records.
    """
    batch_id = uuid4().hex
    OUTPUTS.mkdir(parents=True, exist_ok=True)
    path = OUTPUTS / f"batch-{batch_id}.jsonl"
    print(f"Gazebo batch: {path} ({len(pairs)} pairs)", flush=True)
    records = []

    def save(record):
        records.append(record)
        with path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record) + "\n")

    for index, (seed, scenario) in enumerate(pairs, 1):
        pair_id = uuid4().hex
        record = dict(batch_id=batch_id, index=index, total=len(pairs), scenario=scenario, seed=seed,
                      robot=robot, doorway_look_first=look_first_for(scenario, doorway_look_first),
                      pair_id=pair_id, pair_folder="pair-" + pair_id,
                      status="ok", failed_stage=None, error=None)
        stages = []  # run() adds each step's name as it starts it
        started = time.monotonic()
        print(f"Batch pair {index} of {len(pairs)}: {scenario}, seed {seed}", flush=True)
        try:
            run(scenario, scenarios[scenario], seed, robot, doorway_look_first,
                pair_id=pair_id, on_stage=stages.append)
        except KeyboardInterrupt:
            record.update(status="interrupted", failed_stage=stages[-1] if stages else "setup",
                          error="stopped with Ctrl-C", wall_seconds=round(time.monotonic() - started, 1))
            save(record)
            raise
        except Exception as error:  # record it and go on to the next pair
            record.update(status="failed", failed_stage=stages[-1] if stages else "setup",
                          error=f"{type(error).__name__}: {error}")
        record["wall_seconds"] = round(time.monotonic() - started, 1)
        save(record)
        print(f"Batch pair {index} of {len(pairs)}: {describe(record)}", flush=True)
    ok = sum(r["status"] == "ok" for r in records)
    print(f"Gazebo batch {batch_id}: {ok} of {len(records)} pairs ok -> {path}", flush=True)
    for r in records:
        print(f"  {r['scenario']} seed {r['seed']}: {r['pair_folder']} {describe(r)}", flush=True)
    return records


def describe(record):
    """One batch record as short text, such as "ok" or "failed in adaptive (error)"."""
    if record["status"] == "ok":
        return "ok"
    return f"{record['status']} in {record['failed_stage']} ({record['error']})"


def main(argv=None):
    parser, args = parse_args(argv)
    if args.single:
        return run_single()
    scenarios = {}
    for name in args.scenario:
        try:
            scenarios[name], _ = load(name)
        except (ValueError, OSError) as error:
            parser.error(str(error))
    from carehome_simulation.robots import default_robot, robot_names
    robot = os.environ.get("ROBOT") or default_robot()
    if robot not in robot_names():
        parser.error(f"Unknown robot: {robot}")
    if len(args.pairs) == 1:
        # One pair, exactly as before: no batch file, and a failure stops with its error.
        seed, name = args.pairs[0]
        run_pair(name, scenarios[name], seed, robot, args.doorway_look_first)
    else:
        records = run_batch(args.pairs, scenarios, robot, args.doorway_look_first)
        if any(r["status"] != "ok" for r in records):
            sys.exit(1)


if __name__ == "__main__":
    main()
