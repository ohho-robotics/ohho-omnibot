# OHH-446 VLA Gazebo eval

- Status: ran
- Task: pick up the cube and place it in the bin
- Model: smolvla
- Checkpoint: lerobot/smolvla_base
- Device: cuda (NVIDIA GeForce RTX 5060 Ti)
- GPU: NVIDIA GeForce RTX 5060 Ti
- Torch: 2.11.0+cu128
- LeRobot: 0.4.1
- World: apartment
- Seeds: [446, 447, 448, 449, 450, 451, 452, 453, 454, 455]
- Trials: 10
- Successes: 0
- Success rate: 0.000
- Latency mean / p50 / p95 (ms): 17.203 / 3.15 / 8.054
- Latency source: /policy/inference_ms
- Guard trips: black_frame=0 stale_inference=33 total=33
- Inference errors: 0
- Guard active: True
- Claims task success: False
- Plumbing: False
- Sim only: True
- Final control mode: teleop
- Final policy enabled: False
- Git: def903df3c33507fe615b9b7c72ff05dc9558ff7
- Timestamp UTC: 2026-11-30T02:15:02Z

## Notes

Scored only by cube_in_bin from scripts/eval_pick_place.py. PolicyGuard limits were not changed. The eval driver uses wall time so it can wait for /clock; policy_node use_sim_time is true.

## Trials

| Trial | Seed | Outcome | Success | Duration (s) | Guard trips | Latency mean (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 446 | timeout | False | 45.588 | 4 | 33.497 |
| 2 | 447 | timeout | False | 45.466 | 3 | 14.847 |
| 3 | 448 | timeout | False | 45.525 | 4 | 18.927 |
| 4 | 449 | timeout | False | 45.425 | 3 | 14.761 |
| 5 | 450 | timeout | False | 45.492 | 3 | 12.03 |
| 6 | 451 | timeout | False | 45.472 | 3 | 12.535 |
| 7 | 452 | timeout | False | 45.503 | 3 | 15.965 |
| 8 | 453 | timeout | False | 45.642 | 4 | 18.156 |
| 9 | 454 | timeout | False | 45.769 | 3 | 15.683 |
| 10 | 455 | timeout | False | 45.504 | 3 | 15.985 |
