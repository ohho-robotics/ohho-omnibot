import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
for path in (
    ROOT / "omnibot-ros2" / "omnibot_autonomy",
    ROOT / "omnibot-ai-ros2" / "omnibot_lerobot",
    ROOT / "omnibot-ai-ros2" / "omnibot_rl",
    ROOT / "omnibot-ai-engines",
):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
