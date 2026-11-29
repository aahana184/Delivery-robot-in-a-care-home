"""Run matched fixed-order and adaptive experiments with deterministic navigation."""
import argparse
import json
from collections import deque
from pathlib import Path

from experiments.scenario_input import BLOCKED_ROOMS, ROOM_COSTS, load
from dataclasses import asdict, replace
from uuid import uuid4

from task_manager.core import TaskManager
from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts
from task_manager.models import CostStatus, DeliveryRequest, NavigationOutcome, PathCost, RequestState
from task_manager.policy import BlockageObservation, BlockageStatus, FailureReason, PolicyConfig


REQUESTS = (("room_2", 3, 10), ("room_1", 2, 2), ("room_3", 1, 5))
SCENARIOS = {"clear": 0, "blocked-room-2": 55}
TERMINAL = {RequestState.DELIVERED, RequestState.FAILED, RequestState.REJECTED, RequestState.CANCELLED}


def run(pair_id, scenario, mode, policy, scenario_input=None):
    if scenario_input is None:
        requests = [DeliveryRequest(room, room, priority, 0) for room, priority, _ in REQUESTS]
        blocked_rooms = {"room_2"}
        block_until = SCENARIOS[scenario]
        run_limit = 180
        world = "legacy_mock"
    else:
        data, requests = scenario_input
        world = data["world"]
        blocked_rooms = set(BLOCKED_ROOMS[world])
        policy = replace(policy, request_timeout_s=data["request_timeout_s"])
        run_limit = max(r.created_at for r in requests) + policy.request_timeout_s
        block_until = None  # Persistent for the whole experiment.
    scheduled = deque(requests)
    clock = ManualClock()
    navigation = MockNavigation()
    costs = MockPathCosts({room: PathCost(CostStatus.KNOWN, cost) for room, cost in ROOM_COSTS.items()})
    manager = TaskManager(navigation, costs, clock=clock, run_id=f"{pair_id}-{mode}",
                          policy=replace(policy, mode=mode))
    manager.set_readiness(True, "mock-owner")
    travel_seconds = 5
    navigation_timeout = 30
    manifest = {
        "pair_id": pair_id, "run_id": manager.run_id, "scenario": scenario,
        "backend": "deterministic_mock", "policy": asdict(manager.policy),
        "initial_location": "nurse_station", "started_at": 0, "ready_at": 0,
        "clock": "simulated seconds", "step_seconds": 1, "limit_seconds": run_limit,
        "world": world, "blocked_destinations": sorted(blocked_rooms), "blocked_from": 0, "blocked_until": block_until,
        "clear_travel_seconds": travel_seconds, "navigation_timeout_seconds": navigation_timeout,
        "requests": [{"id": r.request_id, "room": r.destination_id, "priority": r.priority,
                      "cost": ROOM_COSTS[r.destination_id], "created_at": r.created_at}
                     for r in requests],
        "stop_reason": "running",
    }
    manifest_path = manager.logger.path.with_name("manifest.json")
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    while True:
        now = clock()
        while scheduled and scheduled[0].created_at <= now:
            manager.add(scheduled.popleft())
        active = manager.active
        if active:
            blocked = active.destination_id in blocked_rooms and (block_until is None or now < block_until)
            status = BlockageStatus.BLOCKED if blocked else BlockageStatus.PROGRESS
            manager.on_blockage(BlockageObservation(
                manager.run_id, active.attempt_id, active.destination_id, active.ownership_id,
                f"{active.attempt_id}-{now}", now, now + 2, status, source="mock-detector"))
            manager.tick()
            if active.attempt_id in navigation.cancel_requested:
                manager.on_cancel_response(active.attempt_id, True)
                manager.on_result(active.attempt_id, NavigationOutcome.CANCELLED)
            elif blocked and now - submitted_at >= navigation_timeout:
                manager.on_result(active.attempt_id, NavigationOutcome.FAILED,
                                  failure=FailureReason.BLOCKED)
            elif not blocked:
                clear_since = max(submitted_at, block_until) if active.destination_id in blocked_rooms else submitted_at
                if now - clear_since >= travel_seconds:
                    manager.on_result(active.attempt_id, NavigationOutcome.SUCCEEDED)
        manager.tick()
        if not scheduled and all(manager.state_of(r.request_id) in TERMINAL for r in requests):
            reason = "all_requests_terminal"
            break
        if now >= run_limit:
            reason = "run_limit"
            break
        attempt = manager.dispatch()
        if attempt:
            submitted_at = now
            manager.on_goal_response(attempt.attempt_id, True)
        clock.advance(1)
    manifest.update(stopped_at=now, stop_reason=reason,
                    final_states={r.request_id: manager.state_of(r.request_id).value for r in requests})
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manager.logger.path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=[*SCENARIOS, "s1", "s2", "s3", "s4", "s5", "s6"], default="blocked-room-2")
    parser.add_argument("--scenario-zip", type=Path, help="Aahana branch archive (before merge)")
    args = parser.parse_args()
    if args.scenario_zip and args.scenario in SCENARIOS:
        parser.error("--scenario-zip requires a numbered scenario")
    try:
        source = None if args.scenario in SCENARIOS else load(args.scenario, args.scenario_zip)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    pair_id = uuid4().hex
    policy = PolicyConfig()
    print(f"Scenario: {args.scenario} | Pair: {pair_id}")
    for mode in ("fixed_order", "adaptive"):
        path = run(pair_id, args.scenario, mode, policy, source)
        print(f"{mode}: {path}")


if __name__ == "__main__":
    main()
