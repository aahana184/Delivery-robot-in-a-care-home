#!/usr/bin/env python3
"""Summarise only observed official-trial evidence, keeping unstarted trials blank."""
import csv
from collections import Counter
import datetime
import json
from pathlib import Path
import statistics

e=Path(__file__).resolve().parents[1]
commit='993d4d345f67cdfec36c7ea147eedd452080e2bc'
def events(p):return [json.loads(s) for s in p.read_text().splitlines()] if p.exists() else []
rows=[];details=[]
for i in range(1,6):
    run=e/f'mission_{i:02}';row={'mission_id':run.name,'frozen_commit':commit,'attempt_status':'not_started'}
    if not (run/'offline-mission-audit.json').exists():rows.append(row);continue
    a=json.loads((run/'offline-mission-audit.json').read_text());me=events(run/'mission-events.jsonl');de=events(run/'delivery-events.jsonl')
    manifest=json.loads((run/'manifest.json').read_text());terminal=json.loads((run/'terminal.json').read_text())
    start=next((x for x in me if x['event_type']=='mission_state' and x['details'].get('phase')=='EXPLORING'),None)
    stop=next((x for x in me if x['event_type']=='mission_state' and x['details'].get('phase')=='STOPPED'),None)
    hand=next((x for x in me if x['event_type']=='mission_state' and x['details'].get('phase')=='DELIVERING'),None)
    finish=next((x for x in me if x['event_type']=='exploration_finished'),None)
    residual=finish['details'].get('readiness_evidence') or {} if finish else {}
    result=a['exploration_goal_results_by_nav2_status'];arrivals=a['physical_arrivals']
    admitted={x['request_id'] for x in de if x['event_type']=='request_accepted'}
    requested=[r['destination_id'] for r in a['requests']]
    execution=[x['request_id'] for x in de if x['event_type']=='goal_submitted']
    failure=''
    if not a['full_mission_success']:
        failure=stop['details'].get('reason','') if stop else 'Not all deliveries and physical arrivals verified'
        if stop and stop['details'].get('health'):failure+='; '+stop['details']['health']
    hand_at=hand['timestamp']+a['mission_clock_origin_sim_s'] if hand else ''
    start_at=start['timestamp']+a['mission_clock_origin_sim_s'] if start else ''
    end_at=finish['timestamp']+a['mission_clock_origin_sim_s'] if finish else ''
    # Only readiness-completed explorations enter completion-duration statistics.
    duration=finish['timestamp']-start['timestamp'] if start and finish and a['handover'] else ''
    completion_times={k:s['timestamp']+a['delivery_clock_origin_sim_s'] for k,s in a['terminal_statuses'].items() if s['state']=='DELIVERED'}
    row.update(attempt_status='passed' if a['full_mission_success'] else 'failed',startup_outcome='exploration_started' if start else 'failed_before_exploration',
        exploration_start_sim_s=start_at,exploration_end_sim_s=end_at,exploration_duration_sim_s=duration,
        exploration_to_readiness_sim_s=(finish['timestamp']-start['timestamp']) if start and finish and finish['details'].get('outcome') in ('COMPLETE','READY_FOR_DELIVERY_WITH_RESIDUALS') else '',
        observed_until_stop_sim_s=(stop['timestamp']-start['timestamp']) if start and stop and not finish else '',
        exploration_goals_attempted=a['exploration_goals_attempted'],exploration_goals_succeeded=int(result.get('4',0)),
        exploration_goals_aborted=int(result.get('6',0)),exploration_goals_cancelled=int(result.get('5',0)),
        exploration_goals_rejected=a['exploration_goals_rejected'],readiness_outcome=a['exploration_outcome'],
        preflight_candidates_evaluated=sum(x['event_type']=='candidate_preflight' for x in me),
        preflight_candidates_rejected=sum(x['event_type']=='candidate_preflight' and x['details'].get('accepted') is False for x in me),
        handover=a['handover'],ownership_grant_accepted=any(x['event_type']=='ownership_changed' and x['details'].get('ready') for x in de),
        handover_sim_s=hand_at,requests_published=len(a['requests']),requests_admitted=len(admitted),
        request_order=';'.join(requested),delivery_execution_request_order=';'.join(execution),
        delivery_completion_order=';'.join(a['delivery_order']),delivery_completion_sim_s=json.dumps(completion_times),
        deliveries_completed=a['delivered_count'],requests_without_terminal_status=len(admitted-set(a['terminal_statuses'])),
        delivery_latest_states=json.dumps({k:v['state'] for k,v in a.get('latest_delivery_statuses',{}).items()}),
        delivery_nav2_results_by_status=json.dumps(dict(Counter(str(x['details'].get('status')) for x in {v['attempt_id']:v for v in de if v['event_type']=='nav2_result'}.values()))),
        matching_nav2_successes=sum(a['matching_nav2_success']),
        physical_room_arrivals=sum(x['inside_room'] is True for x in arrivals.values()),
        physical_arrival_observations=sum(x['observation_valid'] for x in arrivals.values()),
        strict_position_passes=sum(x['within_strict_0_20_m'] is True for x in arrivals.values()),
        strict_position_observations=sum(x['point_error_m'] is not None for x in arrivals.values()),
        point_errors_m=';'.join(f'{x["point_error_m"]:.9f}' for x in arrivals.values() if x['point_error_m'] is not None),
        mission_success=a['full_mission_success'],failure_reason=failure,
        residual_frontier_cells=residual.get('residual_frontier_cells',a.get('last_observed_frontier_cells','')),
        residual_unknown_m2=residual.get('residual_unknown_m2',''),recording_location=str(Path(run.name)/'bag'),
        recording_bytes=a['recording_bytes'],missing_required_topics=';'.join(a['missing_required_topics']))
    if terminal.get('wall_utc'):
        row['mission_wall_s']=(datetime.datetime.fromisoformat(terminal['wall_utc'])-datetime.datetime.fromisoformat(manifest['official_launch_wall_utc'])).total_seconds()
    rows.append(row);details.append(a)
fields=list(dict.fromkeys(k for row in rows for k in row))
with (e/'mission_results.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
done=[r for r in rows if r['attempt_status'] in ('passed','failed')]
durations=[r['exploration_duration_sim_s'] for r in done if r['exploration_duration_sim_s']!='']
totals={key:sum(int(r.get(key,0)) for r in done) for key in ['deliveries_completed','requests_admitted','physical_room_arrivals','physical_arrival_observations','strict_position_passes','strict_position_observations','exploration_goals_attempted','exploration_goals_succeeded','exploration_goals_aborted','exploration_goals_cancelled','exploration_goals_rejected']}
stats={'official_attempts_accounted_for':len(done),'planned_attempts':5,'handovers':sum(bool(r.get('handover')) for r in done),
       'full_mission_successes':sum(bool(r.get('mission_success')) for r in done),**totals,
       'completed_exploration_durations_sim_s':durations}
ready_durations=[r['exploration_to_readiness_sim_s'] for r in done if r.get('exploration_to_readiness_sim_s') not in ('',None)]
stats['readiness_completed_exploration_durations_sim_s']=ready_durations
stats['readiness_achieved']=len(ready_durations)
stats['planned_delivery_requests']=15
stats['delivery_completion_rate_admitted']=stats['deliveries_completed']/stats['requests_admitted'] if stats['requests_admitted'] else None
stats['conditional_requests_after_confirmed_handover']=sum(r['requests_admitted'] for r in done if r['handover'])
stats['conditional_deliveries_after_confirmed_handover']=sum(r['deliveries_completed'] for r in done if r['handover'])
stats['conditional_delivery_completion_rate']=(stats['conditional_deliveries_after_confirmed_handover']/stats['conditional_requests_after_confirmed_handover'] if stats['conditional_requests_after_confirmed_handover'] else None)
stats['preflight_candidates_rejected']=sum(r['preflight_candidates_rejected'] for r in done)
stats['physical_arrival_rate_delivered']=stats['physical_room_arrivals']/stats['deliveries_completed'] if stats['deliveries_completed'] else None
stats['strict_target_accuracy_rate_observed']=stats['strict_position_passes']/stats['strict_position_observations'] if stats['strict_position_observations'] else None
stats['exploration_goal_success_rate']=stats['exploration_goals_succeeded']/stats['exploration_goals_attempted'] if stats['exploration_goals_attempted'] else None
if ready_durations:stats.update(readiness_exploration_mean_sim_s=statistics.mean(ready_durations),readiness_exploration_median_sim_s=statistics.median(ready_durations),readiness_exploration_min_sim_s=min(ready_durations),readiness_exploration_max_sim_s=max(ready_durations))
if len(done)==5:stats.update(handover_success_rate=stats['handovers']/5,full_mission_success_rate=stats['full_mission_successes']/5,delivery_completion_rate_planned=stats['deliveries_completed']/15)
if durations:stats.update(exploration_mean_sim_s=statistics.mean(durations),exploration_median_sim_s=statistics.median(durations),exploration_min_sim_s=min(durations),exploration_max_sim_s=max(durations))
(e/'aggregate_metrics.json').write_text(json.dumps(stats,indent=2)+'\n')
lines=['# Official mission results','',f'Frozen tag: experiments-final; commit `{commit}`.','',
       '| Mission | Outcome | Confirmed handover | Exploration to readiness, sim s | Goals success/abort/cancel/reject | Deliveries /3 planned | Physical rooms /3 planned | Strict ≤0.20 m /observed |',
       '|---|---|---|---:|---|---|---|---|']
for r in rows:
    completed=r['attempt_status'] in ('passed','failed')
    lines.append('| '+ ' | '.join([r['mission_id'],r['attempt_status'],str(r.get('handover','—')),
        f'{r["exploration_to_readiness_sim_s"]:.3f}' if r.get('exploration_to_readiness_sim_s') not in (None,'') else '—',
        '/'.join(str(r.get(k,'—')) for k in ['exploration_goals_succeeded','exploration_goals_aborted','exploration_goals_cancelled','exploration_goals_rejected']),
        f'{r.get("deliveries_completed","—")}/3',f'{r.get("physical_room_arrivals","—")}/3',
        f'{r.get("strict_position_passes","—")}/{r.get("strict_position_observations","—")}'])+' |')
lines+=['',f'Confirmed handover: {stats["handovers"]}/5 (40%). Full verified mission success: {stats["full_mission_successes"]}/5 (40%). Four of five trials reported exploration readiness; readiness alone was insufficient for confirmed handover.',
        f'Delivery completion: {stats["deliveries_completed"]}/15 planned (40%), or {stats["deliveries_completed"]}/{stats["requests_admitted"]} admitted (66.7%). The two confirmed-handover trials completed 6/6 admitted requests. Trial 04 admitted three requests during a transient grant; one remained POSTPONED and two PENDING at termination. They have no successful completion timestamps.',
        'Independent physical arrivals: 6/6 delivered observations. Strict point accuracy: 4/6 sampled arrivals. Trial 05 Room 2 error was 0.203820 m and Room 3 error 0.212732 m, both failing the unchanged 0.20 m check. Validated pose sample ages were 0.004–0.032 simulation seconds.',
        f'Exploration: {stats["exploration_goals_attempted"]} submitted goals, {stats["exploration_goals_succeeded"]} successes, {stats["exploration_goals_aborted"]} aborts, 0 cancellations and 0 action rejections. There were 8 separate candidate-preflight rejections. Delivery navigation had six successes and one cancellation; no delivery abort was recorded.',
        f'Prespecified completed-handover exploration durations (n=2): mean/median {stats["exploration_mean_sim_s"]:.3f} s; range {stats["exploration_min_sim_s"]:.3f}–{stats["exploration_max_sim_s"]:.3f} s. The table also shows the four actually completed exploration-to-readiness intervals, including failed handovers: mean {stats["readiness_exploration_mean_sim_s"]:.3f} s, median {stats["readiness_exploration_median_sim_s"]:.3f} s, range {stats["readiness_exploration_min_sim_s"]:.3f}–{stats["readiness_exploration_max_sim_s"]:.3f} s. Trial 01 has a 416.816 s censored observation interval and no exploration completion time.',
        'Aggregate metrics are in `aggregate_metrics.json`; CSV values trace to each stopped bag and `offline-mission-audit.json`.','']
for r in done:
    if r['failure_reason']:lines.append(f'- {r["mission_id"]}: {r["failure_reason"]}.')
lines+=['','Handover and full-mission rates use all five official attempts. Full success requires all three matching delivery/Nav2 successes plus physical room arrivals; strict point accuracy is separate. Delivery completion is reported against 15 planned deliveries and the actually admitted requests separately. Successful arrivals require recorded ground-truth positions inside the appropriate physical room; matching DELIVERED/Nav2 messages alone are insufficient. Point error uses actual operator-labelled poses and frozen same-run startup registration. Pose sample ages are retained per arrival.','',
        'Exploration-to-readiness duration spans EXPLORING to exploration_finished. The prespecified confirmed-handover subset and the complete readiness subset are reported separately. Stopped/incomplete exploration has a censored observation interval in the CSV. Mission wall time spans launch to the observed terminal condition, including failed stops; it is not a successful completion time for failed trials. All source event timestamps and clock origins remain in each audit.','',
        'Mission_01 received no labels while the requested change to agent-operated labelling was awaiting approval. Its later health stop is retained as an official failure; this operator delay limits procedural comparability. Missions 02–05 use the explicitly approved agent operator, selecting poses independently from each observed live map and publishing once to the existing label tool. All source, configuration, safety, route and readiness checks are unchanged.','',
        'Readiness with residuals means known-free routes to all required destinations; it does not mean full mapping. Frontier counts and unknown area are robot-map inventories, not ground-truth coverage. These five trials establish neither statistical significance nor general reliability. Historical six-run results, occupancy-threshold replay and trolley recovery are separate experiments; S1 contains no trolley intervention.',
        '', 'Recording quality: two raw /goal_pose inputs are absent (mission_03 Room 1, mission_05 Room 3). Actual destination files match their SHA256 fingerprints in recorded mission events, and production logs/submission records preserve all 12 accepted labels. No missing input was reconstructed. Mission_02 Room 3 was accepted by production but its helper acknowledgement hit a filesystem read race. Every available canonical map stage passed Fatima\'s unmodified loader; all 128 adapter results matched recorded action UUID/statuses and all per-source observed event ranges were contiguous.']
(e/'experimental_summary.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(stats,indent=2))
