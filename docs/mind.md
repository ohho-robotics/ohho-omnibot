# Mind

`agent_node` turns what a person says into a plan, sends it to the [Autonomy manager](autonomy.md), waits, and says what really happened. It never sends motor commands or control modes.

```bash
ros2 launch omnibot_autonomy sim_cup_task.launch.py
ros2 launch omnibot_orchestration agent.launch.py use_sim_time:=true
ros2 topic pub --once /agent/goal std_msgs/msg/String "data: go to the kitchen"
ros2 topic echo /ai/status
```

On a robot, `use_mind:=true` on `hybrid_robot.launch.py` starts both nodes.

## Topics

| Topic | Direction | Content |
|---|---|---|
| `/agent/goal` | in | A request in words. While a question is open, it is the answer. `stop` ends the task at once, whoever started it |
| `/agent/human_response` | in | An answer only |
| `/ai/status` | out | One sentence for each thing that happened |
| `/ai/response_needed` | out | A question, with the possible answers |
| `/agent/loop_trace` | out | Every step of the loop, as JSON |

`/ai/command` is no longer read. A request sent on both topics would run twice.

## When it says "Done"

Only when all of this is true:

- The Autonomy manager reported every step as done, and none was skipped.
- No action failed, unless the same action worked later.
- At least one action ran.

A language model can end a task, but it cannot make it count as done. These are all "Not done", with the reason:

- The manager is not running, refuses the plan, or stops reporting.
- A person is in control, or something else is running.
- Someone ended the task, or nobody answered a question for five minutes.

An emergency stop ends the task. After the reset, ask again.

## What it understands

Without a language model it understands `go to the <place>` and `run <saved plan>` (also `fetch the cup`), as whole sentences. For anything else it does nothing and says what it can do. The tested sentences are in [`test_results.py`](../omnibot-ai-engines/agent_engine/tests/test_results.py). Add to that list with every change.

With `use_scripted_brain:=false` and `ANTHROPIC_API_KEY` set, a language model plans with the same tools.

Places come from [`named_locations.yaml`](../omnibot-ros2/omnibot_hybrid/config/named_locations.yaml), the same file the manager reads.

## Checks

```bash
python -m pytest omnibot-ros2/omnibot_autonomy/test/test_mind.py
launch_test omnibot-ai-ros2/omnibot_orchestration/test/test_agent_launch.py
launch_test omnibot-ros2/omnibot_autonomy/test/mind_sim.py
```

The first one runs Mind against the real manager without ROS. The last one runs in Gazebo (`mind` job): one drive that works and one to a place behind a wall, which must be reported as not done.

## Limits

- It has run in Gazebo only. On a real robot the manager refuses every method that is not in `proven_methods`, and that list is empty.
- To drive, the arm must be folded, so a drive needs MoveIt as well as Nav2.
- A free arm task cannot be checked by the robot. A person is asked whether it worked.
- The old `langchain_agent_node` is retired. No other launch file starts it. Do not run it next to Mind.
