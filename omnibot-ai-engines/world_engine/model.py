# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Predicts the next two seconds of a pick, and from that the risk it fails.

Every 0.2 s it sees the joints, the last command and two small pictures. It
keeps a memory of the try so far. It never outputs an arm command.
"""

from __future__ import annotations

import torch
from torch import nn

JOINTS = 6
CAMERAS = 2
STEP_S = 0.2
AHEAD = 10  # samples, so 2 seconds
GRID = 4
PICTURE = 64  # numbers kept per camera
INPUT = 2 * JOINTS + CAMERAS * PICTURE


class Eyes(nn.Module):
    """A frozen ImageNet ResNet-18, up to the layer that still knows where things are."""

    def __init__(self, pretrained: bool = True) -> None:
        super().__init__()
        from torchvision.models import ResNet18_Weights, resnet18

        net = resnet18(weights=ResNet18_Weights.IMAGENET1K_V1 if pretrained else None)
        self.body = nn.Sequential(
            net.conv1, net.bn1, net.relu, net.maxpool, net.layer1, net.layer2, net.layer3
        )
        self.pool = nn.AvgPool2d(8 // GRID)
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1))
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1))
        self.requires_grad_(False).eval()

    def train(self, mode: bool = True):
        return super().train(False)

    def forward(self, images: torch.Tensor) -> torch.Tensor:
        """(N, camera, 128, 128, 3) uint8 to (N, camera, 4096)."""
        flat = images.flatten(0, 1).permute(0, 3, 1, 2).float() / 255.0
        seen = self.pool(self.body((flat - self.mean) / self.std))
        return seen.flatten(1).unflatten(0, (-1, CAMERAS))


class Scale(nn.Module):
    """Shrinks the picture features and puts every input on the same scale."""

    def __init__(self, features: int = 256 * GRID * GRID) -> None:
        super().__init__()
        self.register_buffer("centre", torch.zeros(CAMERAS, features))
        self.register_buffer("axes", torch.zeros(CAMERAS, features, PICTURE))
        self.register_buffer("mean", torch.zeros(INPUT))
        self.register_buffer("std", torch.ones(INPUT))

    def _join(self, seen, joints, command):
        small = torch.einsum("...cf,cfp->...cp", seen - self.centre, self.axes)
        return torch.cat([joints, command - joints, small.flatten(-2)], dim=-1)

    @torch.no_grad()
    def fit(self, seen, joints, command) -> None:
        """Principal components and scales. Training tries only."""
        self.centre.copy_(seen.mean(0))
        for camera in range(CAMERAS):
            centred = seen[:, camera] - self.centre[camera]
            _, _, axes = torch.pca_lowrank(centred, q=PICTURE, center=False, niter=4)
            self.axes[camera].copy_(axes)
        joined = self._join(seen, joints, command)
        self.mean.copy_(joined.mean(0))
        self.std.copy_(joined.std(0).clamp_min(1e-3))

    def forward(self, seen, joints, command):
        return ((self._join(seen, joints, command) - self.mean) / self.std).clamp(-8, 8)


class WorldModel(nn.Module):
    def __init__(self, hidden: int = 96, dropout: float = 0.3) -> None:
        super().__init__()
        self.hidden = hidden
        self.drop = nn.Dropout(dropout)
        self.memory = nn.GRU(INPUT, hidden, batch_first=True)
        self.future = nn.Sequential(
            nn.Linear(hidden, 2 * hidden), nn.ReLU(), nn.Linear(2 * hidden, AHEAD * INPUT)
        )
        # Starts out as "nothing changes", so training can only add to that.
        nn.init.zeros_(self.future[-1].weight)
        nn.init.zeros_(self.future[-1].bias)
        self.judge = nn.Sequential(
            nn.Linear(hidden + INPUT, 32), nn.ReLU(), nn.Dropout(dropout), nn.Linear(32, 1)
        )

    def forward(self, inputs, state=None):
        """(N, T, INPUT) to the future (N, T, AHEAD, INPUT), risk logit (N, T), state."""
        memory, state = self.memory(self.drop(inputs), state)
        change = self.future(self.drop(memory)).unflatten(-1, (AHEAD, INPUT))
        future = inputs.unsqueeze(-2) + change
        judged = torch.cat([self.drop(memory), future[..., -1, :]], dim=-1)
        return future, self.judge(judged).squeeze(-1), state


class Warner(nn.Module):
    """One sample in, risk out. Several models vote. This is what the robot runs."""

    def __init__(self, eyes: Eyes, scale: Scale, models: list[WorldModel]) -> None:
        super().__init__()
        self.eyes, self.scale, self.models = eyes, scale, nn.ModuleList(models)

    def state_shape(self) -> tuple[int, int, int]:
        return (len(self.models), 1, self.models[0].hidden)

    def forward(self, images, joints, command, state):
        inputs = self.scale(self.eyes(images), joints, command).unsqueeze(1)
        risks, states = [], []
        for index, model in enumerate(self.models):
            _, logit, after = model(inputs, state[index : index + 1])
            risks.append(torch.sigmoid(logit[:, 0]))
            states.append(after)
        return torch.stack(risks).mean(0), torch.cat(states)


def export(warner: Warner, path: str, *, limit: float, trained_on: str) -> None:
    """Save the ONNX file the robot loads, with its warning limit inside."""
    import onnx

    warner = warner.cpu().eval()
    example = (
        torch.zeros(1, CAMERAS, 128, 128, 3, dtype=torch.uint8),
        torch.zeros(1, JOINTS),
        torch.zeros(1, JOINTS),
        torch.zeros(warner.state_shape()),
    )
    torch.onnx.export(
        warner,
        example,
        path,
        input_names=["images", "joints", "command", "state"],
        output_names=["risk", "next_state"],
        opset_version=17,
        dynamo=False,
    )
    model = onnx.load(path)
    for key, value in (("limit", limit), ("step_s", STEP_S), ("trained_on", trained_on)):
        item = model.metadata_props.add()
        item.key, item.value = key, str(value)
    onnx.save(model, path)
