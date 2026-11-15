"""Deterministic policy fixtures: python3 -m task_manager.adaptive_demo [--events]."""
import argparse
import json
from .core import TaskManager
from .models import DeliveryRequest, NavigationOutcome, CostStatus, PathCost
from .policy import PolicyConfig, BlockageObservation, BlockageStatus
from .mocks import ManualClock, MockNavigation, MockPathCosts


def scenario(name):
    clock=ManualClock()
    navigation=MockNavigation()
    manager=TaskManager(navigation,MockPathCosts({
        room:PathCost(CostStatus.KNOWN,cost) for room,cost in
        (('room_1',2),('room_2',10),('room_3',5))}),
        clock=clock,run_id='adaptive-demo-'+name,policy=PolicyConfig())
    manager.set_readiness(True,'mock-owner')
    rooms=(('room_2',3),) if name=='C' else (('room_2',3),('room_1',2),('room_3',1))
    for room,priority in rooms:
        manager.add(DeliveryRequest(room,room,priority,0))

    def start():
        attempt=manager.dispatch()
        manager.on_goal_response(attempt.attempt_id,True)
        return attempt

    def observe(attempt,status):
        manager.on_blockage(BlockageObservation(
            manager.run_id,attempt.attempt_id,attempt.destination_id,attempt.ownership_id,
            f'{clock()}-{status.value}',clock(),clock()+30,status,source='mock-detector'))

    def finish(attempt,outcome=NavigationOutcome.SUCCEEDED):
        manager.on_result(attempt.attempt_id,outcome)

    first=start(); observe(first,BlockageStatus.BLOCKED)
    if name=='B':
        clock.advance(10); observe(first,BlockageStatus.PROGRESS)
        clock.advance(15); manager.tick(); finish(first)
    else:
        clock.advance(20); manager.tick()
        finish(first,NavigationOutcome.CANCELLED)
    if name=='A':
        other=start()
        clock.advance(20); finish(other)  # cooldown expires while serving Room 1
    if name=='C':
        for _ in range(2):
            clock.advance(20); attempt=start(); observe(attempt,BlockageStatus.BLOCKED)
            clock.advance(20); manager.tick(); finish(attempt,NavigationOutcome.CANCELLED)
    else:
        while manager.pending or any(manager.state_of(r).value=='POSTPONED' for r,_ in rooms):
            attempt=start(); clock.advance(1); finish(attempt)
    return {
        'scenario':name,'mode':'deterministic mocks; no physical navigation',
        'deliveries':[e['request_id'] for e in manager.events if e['event_type']=='completion'],
        'cancellations':len(navigation.cancel_requested),
        'attempts':{room:manager.attempts_of(room) for room,_ in rooms},
        'states':{room:manager.state_of(room).value for room,_ in rooms},
        'alerts':[e['details']['reason'] for e in manager.events if e['event_type']=='staff_alert'],
        'events':manager.events,
    }


def run_scenarios():
    return {name:scenario(name) for name in ('A','B','C')}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--events',action='store_true')
    args=parser.parse_args()
    for result in run_scenarios().values():
        if not args.events:
            result={key:value for key,value in result.items() if key!='events'}
        print(json.dumps(result,sort_keys=True))


if __name__=='__main__':
    main()
