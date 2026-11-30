# OHH-446 VLA Gazebo eval

- Status: ran
- Task: pick up the cube and place it in the bin
- Model: openvla
- Checkpoint: openvla/openvla-7b
- Device: cuda (NVIDIA GeForce RTX 5060 Ti)
- GPU: NVIDIA GeForce RTX 5060 Ti
- Torch: 2.11.0+cu128
- LeRobot: 0.4.1
- World: apartment
- Seeds: [446, 447, 448, 449, 450, 451, 452, 453, 454, 455]
- Trials: 10
- Successes: 0
- Success rate: 0.000
- Latency mean / p50 / p95 (ms): 348.201 / 333.797 / 451.767
- Latency source: /policy/inference_ms
- Guard trips: black_frame=0 stale_inference=768 total=768
- Inference errors: 0
- Guard active: True
- Claims task success: False
- Plumbing: False
- Sim only: True
- Final control mode: teleop
- Final policy enabled: False
- Git: 039f52d63539ea2bb4f5819bb54a333ee1cc2f27
- Timestamp UTC: 2026-11-30T02:53:06Z

## Notes

Scored only by cube_in_bin from scripts/eval_pick_place.py. PolicyGuard limits were not changed. The eval driver uses wall time so it can wait for /clock; policy_node use_sim_time is true.

## Trials

| Trial | Seed | Outcome | Success | Duration (s) | Guard trips | Latency mean (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 446 | timeout | False | 45.508 | 72 | 386.996 |
| 2 | 447 | timeout | False | 45.568 | 79 | 324.833 |
| 3 | 448 | timeout | False | 45.538 | 78 | 320.824 |
| 4 | 449 | timeout | False | 45.476 | 78 | 336.301 |
| 5 | 450 | timeout | False | 45.516 | 78 | 333.359 |
| 6 | 451 | timeout | False | 45.564 | 74 | 367.564 |
| 7 | 452 | timeout | False | 45.677 | 77 | 350.316 |
| 8 | 453 | timeout | False | 45.676 | 78 | 353.56 |
| 9 | 454 | timeout | False | 45.504 | 76 | 369.35 |
| 10 | 455 | timeout | False | 45.802 | 78 | 343.751 |
