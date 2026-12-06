# Three questions for the shared team sheet

1. **What is a frontier, and why explore the corridor first?** A frontier is known-free space bordering unknown space. The custom robot's stopping disc makes the doorways restrictive. Wide corridor goals and corridor-side look-ins can reveal room interiors before entry. Unknown cells remain blocked; corridor preference does not bypass path checks.

2. **Why can the robot start delivery while part of the map is unknown?** Readiness checks the required labelled destinations and current known-free routes. It explicitly reports residual frontier cells and unknown area. A confirmed handover additionally requires exploration goals to be drained and delivery ownership accepted. Four trials reached exploration readiness, but only two reached confirmed handover.

3. **Does DELIVERED or Nav2 success prove that the robot physically reached the target?** No. We used recorded simulator positions to check the correct physical room and distance to the actual labelled target. Six room arrivals were verified, but only four were within 0.20 m. The fixed same-run registration and pose-sample ages are retained.

# Additional viva preparation

**Which work was student-developed, and what came from ROS packages?** The team's code provides frontier selection, readiness/ownership coordination, task scheduling, simulation models, checks and evidence tools. SLAM Toolbox supplies the mapping/localisation engine. Nav2 supplies planning, control and recovery. The development log assigns Nur task management, decision policy, unit tests and simulation setup; describe the other components as team integration, not sole authorship.

**Why distinguish sensor range from SLAM range?** The sensor's physical simulation limit is 8 m. The shared SLAM file says 3.5 m, but the custom-robot override loads 8 m. Runtime queries confirmed that limit. A larger software value cannot create valid measurements beyond the sensor, and walls still occlude areas within range. Nav2 costmap observation ranges are separate settings.

**What does the three-scan bootstrap change?** It admits a bounded initial batch of three stationary scans to establish evidence at startup. Later motion/time gates remain in force: 0.1 m translation, 0.1 rad rotation and the configured minimum interval. It does not provide a saved map or permission to move through unknown space.

**What is subcell refinement?** A bounded fallback tests offsets around candidate cell centres. The frozen implementation considers at most 32 cells and 24 offsets per cell. Each endpoint and its connection must satisfy the normal checks; refinement is not a route certificate. Do not claim a refined goal ran merely because the feature exists.

**Why use a 0.42 m clearance disc for a rectangular robot?** The 0.60 × 0.50 m body's half-diagonal is about 0.391 m. The 0.42 m disc covers its corners with margin during turns. Exploration reserves 0.52 m for routes when the 0.10 m tracking allowance is included, and 0.62 m at goal stopping discs with the 0.20 m position tolerance. Readiness also checks both grids and conservative connecting routes.

**What does native Nav2 validation add?** Grid connectivity alone does not prove that the installed planner can return an admissible route from the current robot state. The frozen authority uses the native planning/checking path and checks the returned geometry. The live controller and collision monitor still govern execution. These checks are not a general physical safety guarantee.

**How is simultaneous navigation prevented?** Exploration retains ownership until its active goal has reached a terminal state and its client is quiescent. The mission then requests a delivery grant tied to the run/map session and maintains its readiness lease. A cancelled goal is not assumed stopped before terminal confirmation. Trial 04 demonstrates that an accepted grant can still be revoked before confirmed mission handover.

**How does adaptive scheduling work here?** The live system has unknown path costs, so requests are ordered by priority, creation time and request ID. A blocked or retryable failed request can be postponed while another is served, subject to cooldown, deadline and attempt limits. S1 is a clear-building scenario; its priority order does not prove adaptive superiority.

**Was the 180 s attempt limit active?** The parameter exists, but the frozen mission default sets enforce_adaptive_attempt_timeout=false. The actual run limits included a 900 s request deadline, three attempts, 20 s retry cooldown and 300 s navigation result timeout. Do not describe the paired-run enforced attempt timer as active in these missions.

**How were semantic labels selected?** The approved agent inspected each run's SLAM map and identified the three observed resident-room interiors. Candidates needed a 0.62 m known-free disc. In trials 04–05 a read-only clearance helper ranked points inside visually selected regions. Each point was rechecked and published once as /goal_pose to the existing label tool. Actual poses, grids, messages, rejections and acceptance evidence are retained; no fixture/world destination coordinates were used.

**What are the final denominators?** Confirmed handover and full mission success are each 2/5. Delivery completion is 6/15 planned, or 6/9 admitted. The two confirmed-handover trials completed 6/6 requests. Trial 04's three admitted requests were incomplete at termination. Physical arrival is 6/6 delivered observations; strict point accuracy is 4/6. Those conditional rates do not replace the failed-mission denominator.

**How do you explain the failures?** Report the observations: trial 01 rejected a future-dated odometry stamp; trial 03 rejected clock health after exploration readiness; trial 04 revoked ownership because readiness changed during the grant. The code/configuration stayed frozen. Root causes were not established, so do not attribute them confidently to drift, CPU load or a ROS transport defect.

**Why are the historical experiments separate?** They used older code/configurations. The rejected 0.35 occupancy-threshold candidate was assessed in recorded-input replay, and the live trolley recovery used the earlier 3.5 m robot. Neither belongs in the five fresh S1 rates. The trolley result followed a typed planner error, not sustained detector BLOCKED evidence.

**What should be improved in future work?** Investigate the preserved health/grant failures outside the freeze, repeat trials with controlled semantic-label timing, test varied layouts and occlusions, and evaluate matched policy/range comparisons. More trials and physical testing are needed before general reliability claims. Fatima retains responsibility for the final mapping/localisation analysis.

## Supplementary mission_06 addendum

A separately reported supplementary mission passed handover and all three deliveries/physical room arrivals using the unchanged frozen configuration and pre-approved agent-operated labelling. Exploration took 268.534 simulation seconds; the strict 0.20 m sampled point check passed 1/3. The original five-mission success rate remains 2/5 (40%), with mission_01 retained as failed. This single additional observation cannot isolate approval-delay effects or establish improved reliability. See [report addendum](report_supplementary_addendum.md) and [separate results](supplementary_summary.md).
