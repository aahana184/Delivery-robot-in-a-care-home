# Run-clock seconds relative to NavigationOwnership.clock_origin.
# Detector evidence only; never a physical stop command or a path-cost estimate.
string run_id
string attempt_id
string ownership_id
string destination_id
string observation_id
string source
float64 timestamp
# Exclusive expiry; refresh overlapping BLOCKED evidence to establish continuity.
float64 valid_until
# BLOCKED, CLEAR, PROGRESS or UNKNOWN. IDs unique, timestamps strictly increasing per attempt.
string status
