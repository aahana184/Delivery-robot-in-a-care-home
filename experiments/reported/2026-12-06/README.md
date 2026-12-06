# Delivery scheduling results

Frozen tag: `experiments-final`
Commit: `993d4d345f67cdfec36c7ea147eedd452080e2bc`

Across 45 matched pairs, adaptive delivered 108/135 requests (80.0%) and
fixed order delivered 96/135 (71.1%). All 90 runs were included.

Commands run from the repository root in the prepared ROS container:

```bash
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1 s2 s3 s3_60 s3_300 s4 s5 s6 s7 --seeds 1-3
ROBOT=carehome_delivery_robot python3 -m experiments.ros_pair --scenario s1 s2 s3 s3_60 s3_300 s4 s5 s6 s7 --seeds 4-5
python3 -m experiments.metrics --input experiments/outputs --output experiments/results
python3 -m experiments.plot_results --metrics experiments/results --outputs experiments/outputs --figures experiments/results/figures

```
