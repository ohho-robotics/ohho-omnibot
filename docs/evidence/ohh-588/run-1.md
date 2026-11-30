# OHH-588 sim mixed task

- Sim only: True
- World: apartment
- Model: smolvla
- Checkpoint: lerobot/smolvla_base
- Device: cuda
- GPU: NVIDIA GeForce RTX 5060 Ti
- Torch: 2.11.0+cu128
- LeRobot: 0.4.1
- Budgets (nav / vla / ready s): {'nav': 90.0, 'vla': 45.0, 'ready': 2400.0}
- Final control mode: teleop
- Final policy enabled: False
- Handback confirmed: True
- Handback attempts: 1
- Git: 286bac33265be3662fec420b8d75daf3cc8dca92
- Timestamp UTC: 2026-11-30T06:25:17Z

## Subtasks

| Id | Backend | Status | Reason | Duration (s) |
| --- | --- | --- | --- | --- |
| go-kitchen | nav2 | done | succeeded | 101.835 |
| approach-pick | nav2 | done | succeeded | 139.275 |
| pick-cube | vla | failed | timeout | 46.693 |
| return-bench | nav2 | skipped | Dependency "pick-cube" did not complete | None |

## VLA

- Outcome: timeout
- Success: False
- Scorer: cube_in_bin
- Cube: [0.03756, 1.31544, 0.75]
- Bin: [0.379609, 1.272053, 0.73]

## Replan

- replan_request pick-cube: timeout: cube was not in the bin

## Notes

go-kitchen done (succeeded); approach-pick done (succeeded); pick-cube failed (timeout); return-bench skipped (Dependency "pick-cube" did not complete); replan requested for pick-cube; final control teleop
