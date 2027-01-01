# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""PPO for one continuous-action vector environment. Torch on the CPU."""

from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import torch
from torch import nn


@dataclass(frozen=True)
class Settings:
    steps: int = 32
    epochs: int = 5
    batches: int = 4
    gamma: float = 0.99
    trace: float = 0.95
    clip: float = 0.2
    entropy: float = 0.002
    lr: float = 3e-4
    lowest_lr: float = 1e-4
    bound: float = 0.5
    target_kl: float = 0.012
    width: int = 256


class Scale(nn.Module):
    """Running mean and spread of the observations."""

    def __init__(self, size):
        super().__init__()
        self.register_buffer("mean", torch.zeros(size))
        self.register_buffer("var", torch.ones(size))
        self.register_buffer("seen", torch.tensor(1e-4))

    def update(self, x):
        count = x.shape[0]
        mean, var = x.mean(0), x.var(0, unbiased=False)
        total = self.seen + count
        gap = mean - self.mean
        self.var.copy_(
            (self.var * self.seen + var * count + gap**2 * self.seen * count / total) / total
        )
        self.mean.add_(gap * count / total)
        self.seen.copy_(total)

    def forward(self, x):
        return torch.clamp((x - self.mean) / torch.sqrt(self.var + 1e-6), -8.0, 8.0)


def _network(sizes, last_gain):
    layers = []
    for i, (a, b) in enumerate(zip(sizes, sizes[1:])):
        layer = nn.Linear(a, b)
        final = i == len(sizes) - 2
        nn.init.orthogonal_(layer.weight, last_gain if final else 2**0.5)
        nn.init.zeros_(layer.bias)
        layers += [layer] if final else [layer, nn.ELU()]
    return nn.Sequential(*layers)


class Agent(nn.Module):
    def __init__(self, observation, action, width=256):
        super().__init__()
        self.scale = Scale(observation)
        self.actor = _network((observation, width, width, 128, action), 0.01)
        self.critic = _network((observation, width, width, 128, 1), 1.0)
        self.log_std = nn.Parameter(torch.full((action,), -0.5))

    def dist(self, x):
        std = torch.exp(torch.clamp(self.log_std, -3.0, 0.3))
        return torch.distributions.Normal(self.actor(self.scale(x)), std)

    def value(self, x):
        return self.critic(self.scale(x)).squeeze(-1)

    def forward(self, x):
        """The action used on the robot: the mean, inside [-1, 1]."""
        return torch.clamp(self.actor(self.scale(x)), -1.0, 1.0)


def export(agent, path, observation) -> None:
    torch.onnx.export(
        agent.eval(),
        torch.zeros(1, observation),
        str(path),
        input_names=["obs"],
        output_names=["action"],
        dynamic_axes={"obs": {0: "n"}, "action": {0: "n"}},
        dynamo=False,
    )
    agent.train()


def train(env, folder, updates, settings=Settings(), seed=0, log=print):
    torch.manual_seed(seed)
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    x = torch.from_numpy(env.observe())
    count, size = x.shape
    actions = env.action.shape[1]
    agent = Agent(size, actions, settings.width)
    optim = torch.optim.Adam(agent.parameters(), lr=settings.lr, eps=1e-5)
    lr, first = settings.lr, 0
    saved = folder / "resume.pt"
    if saved.exists():
        state = torch.load(saved, weights_only=True)
        agent.load_state_dict(state["agent"])
        optim.load_state_dict(state["optim"])
        lr, first = state["lr"], state["update"]
    T = settings.steps
    began = time.time()
    tally = {"success": 0, "ended": 0, "lost": 0, "lifted": 0, "returns": 0.0}
    for update in range(first + 1, updates + 1):
        store = {k: torch.zeros(T, count, *s) for k, s in
                 (("x", (size,)), ("a", (actions,)), ("logp", ()), ("r", ()), ("v", ()), ("next", ()), ("end", ()))}
        with torch.no_grad():
            for t in range(T):
                dist = agent.dist(x)
                a = dist.sample()
                store["x"][t], store["a"][t] = x, a
                store["logp"][t], store["v"][t] = dist.log_prob(a).sum(-1), agent.value(x)
                view, reward, ended, late, info = env.step(a.numpy())
                x = torch.from_numpy(view)
                following = agent.value(x)
                if info["last"] is not None:
                    index = torch.from_numpy(late)
                    following[index] = agent.value(torch.from_numpy(info["last"]))[index]
                store["r"][t] = torch.from_numpy(reward).float()
                store["next"][t] = following * torch.from_numpy(~ended).float()
                store["end"][t] = torch.from_numpy(ended | late).float()
                done = ended | late
                tally["ended"] += int(done.sum())
                tally["success"] += int(info["success"].sum())
                tally["lost"] += int(info["lost"].sum())
                tally["lifted"] += int(info["lifted"][done].sum())
                tally["returns"] += float(info["returns"][done].sum())
            gain = torch.zeros(T, count)
            carry = torch.zeros(count)
            for t in reversed(range(T)):
                delta = store["r"][t] + settings.gamma * store["next"][t] - store["v"][t]
                carry = delta + settings.gamma * settings.trace * (1 - store["end"][t]) * carry
                gain[t] = carry
            target = (gain + store["v"]).flatten()
            flat = {k: store[k].flatten(0, 1) for k in ("x", "a", "logp", "v")}
            gain = gain.flatten()
            before = agent.dist(flat["x"])
            old_mean, old_std = before.mean, before.stddev
        total = T * count
        divergence = 0.0
        for _ in range(settings.epochs):
            for pick in torch.randperm(total).chunk(settings.batches):
                dist = agent.dist(flat["x"][pick])
                ratio = torch.exp(dist.log_prob(flat["a"][pick]).sum(-1) - flat["logp"][pick])
                g = gain[pick]
                g = (g - g.mean()) / (g.std() + 1e-8)
                actor = -torch.min(ratio * g, torch.clamp(ratio, 1 - settings.clip, 1 + settings.clip) * g).mean()
                critic = nn.functional.smooth_l1_loss(agent.value(flat["x"][pick]), target[pick])
                # An output far outside [-1, 1] is clipped, so noise no longer
                # changes it and the policy stops trying the other direction.
                wild = torch.square(torch.relu(dist.mean.abs() - 1.0)).sum(-1).mean()
                loss = actor + critic + settings.bound * wild
                loss = loss - settings.entropy * dist.entropy().sum(-1).mean()
                optim.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(agent.parameters(), 1.0)
                optim.step()
                with torch.no_grad():
                    prior = torch.distributions.Normal(old_mean[pick], old_std[pick])
                    divergence = float(torch.distributions.kl_divergence(prior, dist).sum(-1).mean())
                if divergence > 2 * settings.target_kl:
                    lr = max(lr / 1.5, settings.lowest_lr)
                elif divergence < settings.target_kl / 2:
                    lr = min(lr * 1.5, 1e-3)
                for group in optim.param_groups:
                    group["lr"] = lr
        agent.scale.update(flat["x"])
        if update % 10 == 0 or update == updates:
            ended = max(tally["ended"], 1)
            row = {
                "update": update,
                "steps": update * total,
                "seconds": round(time.time() - began),
                "success": round(tally["success"] / ended, 3),
                "lifted": round(tally["lifted"] / ended, 3),
                "lost": round(tally["lost"] / ended, 3),
                "return": round(tally["returns"] / ended, 2),
                "episodes": tally["ended"],
                "std": round(float(agent.log_std.exp().mean()), 3),
                "lr": round(lr, 6),
            }
            log(json.dumps(row))
            with (folder / "progress.jsonl").open("a") as handle:
                handle.write(json.dumps(row) + "\n")
            tally = {k: type(v)(0) for k, v in tally.items()}
        if update % 50 == 0 or update == updates:
            torch.save(
                {"agent": agent.state_dict(), "optim": optim.state_dict(), "lr": lr, "update": update},
                saved,
            )
            export(agent, folder / "policy.onnx", size)
    (folder / "settings.json").write_text(json.dumps({**asdict(settings), "updates": updates, "seed": seed, "copies": count}, indent=2))
    return agent
