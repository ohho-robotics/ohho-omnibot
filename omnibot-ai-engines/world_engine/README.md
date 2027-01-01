# world_engine: warn that a pick is failing

A small world model watches a pick by the learned policy. It predicts the next
two seconds of the joints, the command and the camera features, and turns that
into a risk from 0 to 1. When the risk passes a fixed limit it raises a warning.

**It moves nothing and stops nothing.** `pick_warning_node` publishes
`/policy/warning`, and `autonomy_manager` copies it into
`/ohho/autonomy/state` as `pick_warning` for people to read.

**Simulation only.** It learned from the flow matching policy picking one cube
in the `apartment` world. Train it again for another policy, object, camera or
robot. Nothing here has been tried on a real robot.

## Result on unseen tries

60 new simulated tries on 1 January 2027, seeds 9000 to 9059, with the model
running live. The model, its limit and the pass mark were fixed before the test.

| | Result | Pass mark |
| --- | --- | --- |
| Failures warned about within 25 s | 29 of 29 | at least half |
| Good picks with a false alarm | 2 of 30 | at most 15% |
| Two-second prediction error | 0.33 | below 0.66, the error of assuming nothing changes |

- Half of the warnings came within 11 seconds. A failed try runs for 60 seconds.
- A plain stopwatch would have to wait about 34 seconds to stay under the same
  false alarm mark, because good picks took 26 to 39 seconds.
- One try was left out: the policy server lost 69 of its answers, and the limit
  for that was set at 30 before the test. It was a good pick without a warning.
- 30 good picks are few. The true false alarm rate is likely 2% to 21%, so it
  could be above the 15% mark.
- Running the recordings through the model again gave the same warnings.
- Whether the two-second prediction makes the warning better than one trained
  without it was not measured.

## Train it

1. Record tries. Failed ones are needed as well as good ones. Add
   `record_tries:=/out/tries` to the scored run in the
   [evaluation guide](../../docs/vla-gazebo-eval.md). Each try becomes
   `try-NNN.npz`, next to the `progress.jsonl` of the same run.
2. Train on some runs, and set the limit on others. Keep the test runs out of both.

```bash
PYTHONPATH=omnibot-ai-engines python -m world_engine.train \
  --train runs/a runs/b --limit runs/c --out warning
```

It needs torch, torchvision, onnx and onnxruntime. The tested model used 119
tries (57 failed) for training and 40 others (22 failed) for the limit.

It first learns only to predict. Then the predictor is frozen and the risk is
learned on top, because training both at once made the prediction worse than
assuming nothing changes. Five models vote. The limit is the lowest one that
lets at most 10% of the good `--limit` picks raise a warning.

`warning/report.json` holds the scores, `warning/warning.onnx` the model with
its limit inside. It runs on a CPU, five times a second.

## Run it

```bash
ros2 launch omnibot_lerobot policy_inference.launch.py warning_model:=/path/warning.onnx
```

`/policy/warning` is JSON: `loaded`, `error`, `active`, `risk`, `limit`,
`warning`, `warned_at_s`, `trained_on`. A warning stays on until the try ends.
