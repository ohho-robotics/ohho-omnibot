"""SmolVLA policy adapter (HuggingFace LeRobot)."""

from __future__ import annotations

import numpy as np

from .base import PolicyAdapter
from .registry import register

try:
    import torch

    TORCH_AVAILABLE = True
except ImportError:
    TORCH_AVAILABLE = False

try:
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

    LEROBOT_AVAILABLE = True
except ImportError:
    try:
        from lerobot.common.policies.smolvla.modeling_smolvla import SmolVLAPolicy

        LEROBOT_AVAILABLE = True
    except ImportError:
        LEROBOT_AVAILABLE = False


def robot_action(action) -> np.ndarray:
    """Pad or trim a policy vector to the 9-D robot action."""
    if hasattr(action, "detach"):
        action = action.detach()
    if hasattr(action, "cpu"):
        action = action.cpu()
    arr = np.asarray(action, dtype=np.float32).reshape(-1)
    out = np.zeros(9, dtype=np.float32)
    width = min(9, int(arr.size))
    if width:
        out[:width] = arr[:width]
    return out


def _visual_feature_names(policy) -> list[str]:
    config = getattr(policy, "config", None)
    features = getattr(config, "image_features", None)
    if isinstance(features, dict) and features:
        return [str(name) for name in features]
    inputs = getattr(config, "input_features", None) or {}
    names = []
    for name, feature in inputs.items():
        kind = getattr(feature, "type", None)
        label = getattr(kind, "name", str(kind))
        if "VISUAL" in str(label).upper() or "image" in str(name):
            names.append(str(name))
    return names


def _state_dim(policy) -> int:
    config = getattr(policy, "config", None)
    inputs = getattr(config, "input_features", None) or {}
    feature = inputs.get("observation.state") if isinstance(inputs, dict) else None
    shape = getattr(feature, "shape", None)
    if shape:
        return int(shape[0])
    return 6


def _fit_state(state, width: int, device):
    if hasattr(state, "detach"):
        tensor = state
    else:
        tensor = torch.as_tensor(state)
    if tensor.ndim == 1:
        tensor = tensor.unsqueeze(0)
    if device is not None:
        tensor = tensor.to(device)
    last = int(tensor.shape[-1])
    if last > width:
        return tensor[..., :width]
    if last < width:
        pad = torch.zeros(
            *tensor.shape[:-1],
            width - last,
            dtype=tensor.dtype,
            device=tensor.device,
        )
        return torch.cat((tensor, pad), dim=-1)
    return tensor


@register("smolvla")
class SmolVLAAdapter(PolicyAdapter):
    """Wraps lerobot SmolVLAPolicy with the standard PolicyAdapter interface."""

    def __init__(self):
        self._policy = None
        self._device = None
        self._preprocessor = None
        self._postprocessor = None
        self._visual_keys: list[str] = []
        self._state_dim = 6

    def load(self, checkpoint: str, device: str = "cuda") -> None:
        if not LEROBOT_AVAILABLE:
            raise ImportError(
                "lerobot is required for SmolVLA.\n"
                '  pip install "lerobot @ git+https://github.com/huggingface/lerobot.git"'
            )
        if not TORCH_AVAILABLE:
            raise ImportError("torch is required: pip install torch")

        dev = torch.device(
            device if (device == "cuda" and torch.cuda.is_available()) else "cpu"
        )
        self._device = dev
        self._policy = SmolVLAPolicy.from_pretrained(checkpoint)
        self._policy = self._policy.to(dev)
        self._policy.eval()
        self._visual_keys = _visual_feature_names(self._policy)
        self._state_dim = _state_dim(self._policy)
        self._preprocessor = None
        self._postprocessor = None
        try:
            from lerobot.policies.factory import make_pre_post_processors

            self._preprocessor, self._postprocessor = make_pre_post_processors(
                self._policy.config,
                pretrained_path=checkpoint,
            )
        except Exception as exc:
            raise RuntimeError(f"SmolVLA preprocessor did not load: {exc}") from exc

    def reset(self) -> None:
        if self._policy is not None and hasattr(self._policy, "reset"):
            self._policy.reset()

    def select_action(self, obs: dict) -> np.ndarray:
        if self._policy is None:
            return np.zeros(self.action_dim, dtype=np.float32)
        batch = self._observation_batch(obs)
        if self._preprocessor is not None:
            batch = self._preprocessor(batch)
        with torch.no_grad():
            action = self._policy.select_action(batch)
        if self._postprocessor is not None:
            action = self._postprocessor(action)
        return robot_action(action)

    def _observation_batch(self, obs: dict) -> dict:
        """Map wrist/BEV and the arm state onto the checkpoint's feature names.

        ``smolvla_base`` was trained with its own camera names and a 6-D arm
        state. The policy node still publishes the robot keys. Extra cameras
        the checkpoint lists are left out so the model masks them as empty.
        """
        batch: dict = {}
        images = [obs[key] for key in self.image_keys if obs.get(key) is not None]
        for index, name in enumerate(self._visual_keys):
            if index >= len(images):
                break
            batch[name] = images[index]
        state = obs.get(self.state_key)
        if state is not None:
            batch[self.state_key] = _fit_state(state, self._state_dim, self._device)
        task = obs.get(self.task_key) if self.task_key else obs.get("task")
        if isinstance(task, (list, tuple)):
            task = task[0] if task else ""
        batch["task"] = "" if task is None else str(task)
        return batch

    @property
    def image_keys(self) -> list[str]:
        return ["observation.images.wrist", "observation.images.bev"]

    @property
    def task_key(self):
        return "task"

    @property
    def action_dim(self) -> int:
        return 9

    @property
    def image_size(self) -> tuple[int, int]:
        return (320, 240)
