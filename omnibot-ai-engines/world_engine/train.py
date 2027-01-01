# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Train the pick warning from recorded simulator runs.

    PYTHONPATH=omnibot-ai-engines python -m world_engine.train \
        --train runs/a runs/b --limit runs/c --out warning

Each run folder holds ``tries/try-NNN.npz`` from ``record_tries:=`` and the
``progress.jsonl`` of the same scored run. The ``--limit`` runs only set the
warning limit. Keep the test runs out of both.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F
from torch.nn.utils.rnn import pad_sequence

from world_engine import measure
from world_engine.model import AHEAD, Eyes, Scale, Warner, WorldModel, export


MAX_LOST_ANSWERS = 30  # of about 600. More is a broken server, not a bad pick.


def load_run(folder: Path) -> list[dict]:
    """Every recorded try with its result. Refuses a folder that does not line up."""
    with open(folder / "progress.jsonl", encoding="utf8") as log:
        rows = [json.loads(line) for line in log]
    rows = [row for row in rows if row["event"] == "trial_finished"]
    files = sorted((folder / "tries").glob("try-*.npz"))
    if len(files) != len(rows):
        raise ValueError(f"{folder}: {len(files)} recordings for {len(rows)} results")
    tries = []
    for path, row in zip(files, rows):
        with np.load(path) as data:
            one = {key: data[key] for key in ("t", "joints", "command", "images")}
        if abs(float(one["t"][-1]) - row["duration_s"]) > 2.0:
            raise ValueError(f"{path} is {one['t'][-1]:.0f} s, its result {row['duration_s']} s")
        if row["outcome"] == "pose_unread":
            continue  # The result is not known.
        if row["inference_errors"] > MAX_LOST_ANSWERS:
            print(f"left out {path}: the policy lost {row['inference_errors']} answers")
            continue
        one.update(success=bool(row["success"]), seed=row["seed"])
        tries.append(one)
    return tries


@torch.no_grad()
def see(eyes: Eyes, tries: list[dict], device: str) -> None:
    """Replace the pictures with features. The pictures are not needed again."""
    for one in tries:
        images = torch.from_numpy(one.pop("images"))
        parts = [eyes(images[i : i + 64].to(device)) for i in range(0, len(images), 64)]
        one["seen"] = torch.cat(parts)
        for key in ("joints", "command"):
            one[key] = torch.from_numpy(one[key]).to(device)


def make_scale(tries: list[dict], device: str) -> Scale:
    scale = Scale().to(device)
    scale.fit(*(torch.cat([one[key] for one in tries]) for key in ("seen", "joints", "command")))
    return scale


def inputs_of(scale: Scale, tries: list[dict]) -> list[torch.Tensor]:
    return [scale(one["seen"], one["joints"], one["command"]) for one in tries]


def future_loss(future, inputs, alive):
    """Error of the predicted next samples, over every step ahead."""
    total = 0.0
    for k in range(min(AHEAD, inputs.shape[1] - 1)):
        gap = F.mse_loss(future[:, : -(k + 1), k], inputs[:, k + 1 :], reduction="none")
        total = total + gap.mean(-1)[alive[:, k + 1 :]].mean() / AHEAD
    return total


def risk_loss(logit, failed, alive):
    """Every try counts the same, however long it ran."""
    each = F.binary_cross_entropy_with_logits(
        logit, failed[:, None].expand_as(logit), reduction="none"
    )
    return ((each * alive).sum(1) / alive.sum(1)).mean()


def fit(
    inputs, failed, *, seed: int, epochs: int, judge_epochs: int, device: str
) -> WorldModel:
    """Learn to predict first. Then learn to judge, without changing the prediction."""
    torch.manual_seed(seed)
    model = WorldModel().to(device)
    labels = torch.tensor(failed, dtype=torch.float32, device=device)
    for judging, rounds in ((False, epochs), (True, judge_epochs)):
        learned = list((model.judge if judging else model).parameters())
        optimiser = torch.optim.AdamW(learned, lr=1e-3, weight_decay=1e-2)
        plan = torch.optim.lr_scheduler.CosineAnnealingLR(optimiser, rounds)
        for _ in range(rounds):
            for batch in torch.randperm(len(inputs)).split(16):
                chosen = [inputs[i] for i in batch]
                lengths = torch.tensor([len(x) for x in chosen], device=device)
                padded = pad_sequence(chosen, batch_first=True)
                alive = torch.arange(padded.shape[1], device=device)[None] < lengths[:, None]
                future, logit, _ = model(padded)
                if judging:
                    loss = risk_loss(logit, labels[batch.to(device)], alive)
                else:
                    loss = future_loss(future, padded, alive)
                optimiser.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(learned, 1.0)
                optimiser.step()
            plan.step()
    return model.eval()


@torch.no_grad()
def risks(models, inputs) -> list[np.ndarray]:
    return [
        torch.stack([torch.sigmoid(m(x[None])[1][0]) for m in models]).mean(0).cpu().numpy()
        for x in inputs
    ]


@torch.no_grad()
def foresight(models, inputs) -> dict[str, float]:
    """Error two seconds ahead, against assuming that nothing changes."""
    ours, still = [], []
    for x in inputs:
        if len(x) > AHEAD:
            future = torch.stack([m(x[None])[0][0, :-AHEAD, -1] for m in models]).mean(0)
            ours.append((future - x[AHEAD:]).square().mean(-1))
            still.append((x[:-AHEAD] - x[AHEAD:]).square().mean(-1))
    return {"model": float(torch.cat(ours).mean()), "nothing_changes": float(torch.cat(still).mean())}


def judge(tries, risk, limit):
    return [
        {"success": one["success"], "warned_at": measure.warned_at(one["t"], r, limit)}
        for one, r in zip(tries, risk)
    ]


def worst_good(tries, risk) -> list[float]:
    return [float(r.max()) for one, r in zip(tries, risk) if one["success"]]


def cross_check(tries, *, votes: int, folds: int = 5, **how) -> dict:
    """Score each training try with models that never saw it."""
    device = how["device"]
    order = np.random.default_rng(0).permutation(len(tries))
    out = [None] * len(tries)
    for fold in range(folds):
        held = set(order[fold::folds].tolist())
        kept = [one for i, one in enumerate(tries) if i not in held]
        scale = make_scale(kept, device)
        inputs = inputs_of(scale, kept)
        failed = [not one["success"] for one in kept]
        models = [fit(inputs, failed, seed=s, **how) for s in range(votes)]
        for i in held:
            out[i] = risks(models, inputs_of(scale, [tries[i]]))[0]
    limit = measure.pick_limit(worst_good(tries, out))
    return {"limit": limit, **measure.summary(judge(tries, out, limit))}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--train", nargs="+", type=Path, required=True)
    parser.add_argument("--limit", nargs="+", type=Path, default=[])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--epochs", type=int, default=60, help="rounds of prediction")
    parser.add_argument("--judge-epochs", type=int, default=30, help="rounds of judging")
    parser.add_argument("--votes", type=int, default=5)
    parser.add_argument("--trained-on", default="simulation")
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()

    how = {"epochs": args.epochs, "judge_epochs": args.judge_epochs, "device": args.device}
    eyes = Eyes().to(args.device)
    tries = [one for folder in args.train for one in load_run(folder)]
    see(eyes, tries, args.device)
    report = {
        "tries": len(tries),
        "failed": sum(not one["success"] for one in tries),
        "epochs": args.epochs,
        "judge_epochs": args.judge_epochs,
        "cross_check": cross_check(tries, votes=args.votes, **how),
    }
    args.out.mkdir(parents=True, exist_ok=True)
    if args.limit:
        held = [one for folder in args.limit for one in load_run(folder)]
        if {one["seed"] for one in held} & {one["seed"] for one in tries}:
            raise ValueError("a try is in both --train and --limit")
        see(eyes, held, args.device)
        scale = make_scale(tries, args.device)
        inputs = inputs_of(scale, tries)
        failed = [not one["success"] for one in tries]
        models = [fit(inputs, failed, seed=s, **how) for s in range(args.votes)]
        ahead = inputs_of(scale, held)
        risk = risks(models, ahead)
        limit = measure.pick_limit(worst_good(held, risk))
        report.update(
            limit=limit,
            limit_runs=measure.summary(judge(held, risk, limit)),
            two_seconds_ahead=foresight(models, ahead),
        )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(json.dumps(report, indent=2))
    if args.limit:
        export(
            Warner(eyes, scale, models),
            str(args.out / "warning.onnx"),
            limit=limit,
            trained_on=args.trained_on,
        )


if __name__ == "__main__":
    main()
