"""Compact ACT for Revo2.  No simulator, teacher or hardware dependencies."""

import argparse, json, math, time
from pathlib import Path
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from revo2_dataset import Revo2Dataset

CAMERAS = ["head", "third_view"]
KEYS = ["observation.images." + c for c in CAMERAS]


def resize(x):
    return F.interpolate(x.float(), (48, 64), mode="area")


class ACT(nn.Module):
    """Conditional action-chunk VAE. Inference uses the zero latent."""

    def __init__(self, k=16, d=64, z=12):
        super().__init__()
        self.k = k
        self.register_buffer("center", torch.zeros(36))
        self.register_buffer("scale", torch.ones(36))
        self.register_buffer("unit", torch.ones(26))
        self.state = nn.Linear(36, d)
        self.vision = nn.Sequential(
            nn.Conv2d(3, 16, 5, 4, 2),
            nn.GroupNorm(4, 16),
            nn.GELU(),
            nn.Conv2d(16, 32, 3, 2, 1),
            nn.GroupNorm(4, 32),
            nn.GELU(),
            nn.Conv2d(32, d, 3, 2, 1),
            nn.GroupNorm(4, d),
            nn.GELU(),
        )
        self.action = nn.Linear(26, d)
        self.cls = nn.Parameter(torch.randn(1, 1, d) * 0.1)
        self.history_pos = nn.Parameter(torch.randn(1, k + 2, d) * 0.1)
        self.posterior = nn.TransformerEncoder(
            nn.TransformerEncoderLayer(d, 4, d * 3, 0.05, batch_first=True),
            1,
            enable_nested_tensor=False,
        )
        self.gauss = nn.Linear(d, z * 2)
        self.latent = nn.Linear(z, d)
        self.pos = nn.Parameter(torch.randn(1, 26, d) * 0.2)
        self.fuse = nn.TransformerEncoder(
            nn.TransformerEncoderLayer(d, 4, d * 3, 0.05, batch_first=True),
            1,
            enable_nested_tensor=False,
        )
        self.query = nn.Parameter(torch.randn(1, k, d) * 0.2)
        self.decode = nn.TransformerDecoder(
            nn.TransformerDecoderLayer(d, 4, d * 3, 0.05, batch_first=True), 2
        )
        self.readout = nn.Linear(d, 26)

    def forward(self, images, state, targets=None, pad=None):
        b = len(state)
        s = self.state(((state - self.center) / self.scale).clamp(-6, 6))[:, None]
        kl = state.new_zeros(())
        z = state.new_zeros(b, self.latent.in_features)
        if targets is not None:
            seq = torch.cat(
                [
                    self.cls.expand(b, -1, -1),
                    s,
                    self.action((targets - state[:, None, :26]) / self.unit),
                ],
                1,
            )
            enc = self.posterior(
                seq + self.history_pos,
                src_key_padding_mask=F.pad(pad, (2, 0), value=False),
            )
            mu, logvar = self.gauss(enc[:, 0]).chunk(2, -1)
            logvar = logvar.clamp(-8, 8)
            kl = 0.5 * (mu.square() + logvar.exp() - 1 - logvar).sum(-1).mean()
            z = mu + torch.randn_like(mu) * torch.exp(0.5 * logvar)
        v = (
            self.vision(images.flatten(0, 1) * 2 - 1)
            .flatten(2)
            .transpose(1, 2)
            .reshape(b, 24, -1)
        )
        mem = self.fuse(torch.cat([s, self.latent(z)[:, None], v], 1) + self.pos)
        delta = self.readout(self.decode(self.query.expand(b, -1, -1), mem))
        return state[:, None, :26] + delta * self.unit, kl


class Samples:
    def __init__(self, root, k):
        ds = self.ds = Revo2Dataset(root, k)
        if (
            ds.info["profile"] != "paced"
            or ds.info["fps"] != 20
            or ds.info["cameras"] != CAMERAS
            or len(ds.ends) < 2
        ):
            raise ValueError("Need at least two complete paced episodes at 20 Hz")
        self.state = torch.tensor(
            np.concatenate([d["observation.state"] for _, d in ds.episodes])
        )
        self.action = torch.tensor(
            np.concatenate([d["action"] for _, d in ds.episodes])
        )
        self.end = torch.repeat_interleave(
            torch.tensor(ds.ends), torch.tensor(np.diff([0] + ds.ends))
        )
        self.cache = None
        if len(ds) < 6000:
            self.cache = torch.stack([self.image(i) for i in range(len(ds))])

    def image(self, i):
        row = self.ds[i]
        return resize(torch.from_numpy(np.stack([row[key] for key in KEYS])))

    def batch(self, ix, device):
        ids = ix[:, None] + torch.arange(self.ds.chunk_size)
        end = self.end[ix, None]
        images = (
            self.cache[ix]
            if self.cache is not None
            else torch.stack([self.image(i) for i in ix.tolist()])
        )
        return [
            x.to(device)
            for x in (
                images,
                self.state[ix],
                self.action[torch.minimum(ids, end - 1)],
                ids >= end,
            )
        ]

    def normalize(self, net, n):
        net.center.copy_(self.state[:n].mean(0))
        net.scale.copy_(self.state[:n].std(0).clamp_min(0.04))
        end = self.end[:n]
        idx = torch.minimum(torch.arange(n) + net.k - 1, end - 1)
        net.unit.copy_((self.action[idx] - self.state[:n, :26]).std(0).clamp_min(0.025))


@torch.inference_mode()
def evaluate(net, data, start, end, device):
    net.eval()
    sums = torch.zeros(3, device=device)
    valid = 0
    for i in range(start, end, 48):
        x, s, a, p = data.batch(torch.arange(i, min(i + 48, end)), device)
        pred, _ = net(x, s)
        err = (pred - a).abs().mean(-1)
        sums[0] += err[~p].sum()
        sums[1] += err[:, 0].sum()
        sums[2] += (a - s[:, None, :26]).abs().mean(-1)[~p].sum()
        valid += (~p).sum().item()
    net.train()
    return dict(
        zip(
            ["chunk_mae_rad", "first_mae_rad", "hold_chunk_mae_rad"],
            (sums / torch.tensor([valid, end - start, valid], device=device)).tolist(),
        )
    )


def train(args):
    torch.set_num_threads(args.threads)
    torch.manual_seed(args.seed)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    out = args.out
    out.mkdir(exist_ok=True, parents=True)
    print("device", device, flush=True)
    data = Samples(args.data, args.chunk)
    n = len(data.ds)
    split = data.ds.ends[-max(1, math.ceil(len(data.ds.ends) * 0.1)) - 1]
    report = dict(
        episodes=len(data.ds.ends),
        frames=n,
        split=split,
        device=str(device),
        seed=args.seed,
        chunk=args.chunk,
        batch=args.batch,
    )
    for tag, count, steps in [
        ("holdout", split, args.val_steps),
        ("all", n, args.steps),
    ]:
        if not steps:
            continue
        net = ACT(args.chunk)
        data.normalize(net, count)
        net.to(device)
        opt = torch.optim.AdamW(net.parameters(), lr=5e-4, weight_decay=0.001)
        sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, steps, eta_min=3e-5)
        lo = split if tag == "holdout" else 0
        stats = report[tag] = dict(
            steps=steps, before=evaluate(net, data, lo, n, device)
        )
        print(tag, stats, flush=True)
        start = time.monotonic()
        for t in range(1, steps + 1):
            x, s, a, p = data.batch(torch.randint(count, (args.batch,)), device)
            pred, kl = net(x, s, a, p)
            l1 = ((pred - a).abs() / net.unit).mean(-1)[~p].mean()
            loss = l1 + 0.01 * kl
            opt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 1.0, error_if_nonfinite=True)
            opt.step()
            sched.step()
            if t % 100 == 0 or t == steps:
                print(
                    tag,
                    t,
                    round(loss.item(), 5),
                    round(time.monotonic() - start, 2),
                    flush=True,
                )
        stats["after"] = evaluate(net, data, lo, n, device)
        print(tag, stats["after"], flush=True)
        torch.save(
            dict(
                version=1,
                weights=net.state_dict(),
                chunk=args.chunk,
                info=data.ds.info,
                train_frames=count,
            ),
            out / (tag + ".pt"),
        )
        (out / "metrics.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("data", type=Path)
    p.add_argument("--out", type=Path, default=Path("act_run"))
    for key, v in dict(
        steps=600, val_steps=300, threads=3, chunk=16, batch=24, seed=42
    ).items():
        p.add_argument("--" + key.replace("_", "-"), type=int, default=v)
    args = p.parse_args()
    if min(args.batch, args.steps, args.threads, args.chunk) < 1 or args.val_steps < 0:
        p.error("invalid training parameters")
    train(args)
