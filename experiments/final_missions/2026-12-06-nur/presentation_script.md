# Personal contribution slide outline

1. **Task management and simulation setup:** custom robot; our scheduling/decision code; SLAM Toolbox and Nav2 as reused components. Identify exploration and mission integration as team work, with Fatima's and Abdulmajeed's contributions credited.
2. **From exploration to delivery:** corridor-first observations, external room labels, checked readiness, exclusive navigation ownership and priority-based adaptive dispatch. Show one map and the handover event, not implementation listings.
3. **Five fresh trials:** two full successes, three retained failures, six physical arrivals and four strict point passes. Explain the grant/health failures and the limited experimental scope.

The separate demo is 3 min 32 s. Use an agreed excerpt in a time-limited group slot; the spoken contribution below is approximately 2½–3 minutes at a normal technical presentation pace.

# Spoken script

My contribution covered the task manager, decision policy and simulation setup. I evaluated these within the complete robot system, including the team's exploration, SLAM, navigation and safety integration.

The custom robot starts without a saved map. Its LiDAR reaches eight metres, and we verified that the loaded SLAM limit is also eight metres. SLAM Toolbox builds the map and estimates position. Our exploration layer selects frontiers on that map, while Nav2 plans and executes the movement.

The final strategy prefers corridor goals and observes narrow room entrances from outside before attempting entry. A three-scan bootstrap provides initial mapping evidence. Clearance and native path checks remain active, including when the explorer refines a goal within a map cell.

Room names are supplied through a separate labelling tool. For these final trials, an approved agent operator selected observed free room interiors through the same interface. This is external semantic input, so we do not claim automatic room recognition.

Delivery starts only after exploration navigation has drained and readiness and ownership checks succeed. The adaptive manager orders the clear-building S1 requests by priority: urgent Room 2, then Rooms 1 and 3. Its postponement and retry mechanisms remain available, but this scenario does not demonstrate an advantage over a fixed-order controller.

We retained all five fresh attempts at the frozen revision. Two completed handover and all three deliveries, giving forty per cent full-mission success. The other three stopped on odometry health, clock health or a changed readiness grant. We did not repair or replace those trials.

Ground truth confirmed six physical room arrivals. Four met the separate twenty-centimetre target check. The successful handovers followed approximately 297 and 332 seconds of exploration, although unknown areas remained.

These results show that the integrated pipeline can complete the mission, while the failures expose limits in its handover and health handling. Five trials in one simulated building cannot establish general reliability or prove that the longer LiDAR range is superior.

# Video cue

The MP4 shows mission_02 only, with explicit speed labels and verified milestone captions. The original recording is retained. Room labels were submitted through the production interface off-screen; captions identify their recorded acceptance. The RViz RobotModel display retains the historical name “TurtleBot3”, while the selected and rendered robot is the frozen custom model.

## Supplementary mission_06 addendum

A separately reported supplementary mission passed handover and all three deliveries/physical room arrivals using the unchanged frozen configuration and pre-approved agent-operated labelling. Exploration took 268.534 simulation seconds; the strict 0.20 m sampled point check passed 1/3. The original five-mission success rate remains 2/5 (40%), with mission_01 retained as failed. This single additional observation cannot isolate approval-delay effects or establish improved reliability. See [report addendum](report_supplementary_addendum.md) and [separate results](supplementary_summary.md).
