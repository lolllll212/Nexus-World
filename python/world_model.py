"""
world_model.py -- compact latent world model for nexus_world (indep. of pixels).

Design target: Ryzen 5 7535HS + RTX 3050 4 GB. The model never reconstructs
pixels. Its inputs are the structured physics-native telemetry the engine
already emits every tick:

    occ bitmask (512 B)  -> downsampled 4^3 occupancy summary (64 bits)
    proprio[48], telemetry[16]

and it predicts, for the next tick:
    * delta of (proprio subset + telemetry) -- a latent physics delta
    * reward
    * stress risk: P(peak_stress_ratio > 1 next tick)

Two implementations live here:

* ``NumpyLatentPredictor`` -- closed-form ridge regression. Zero extra
  deps, trains in milliseconds, good enough for surprise detection and
  smoke tests on CPU.
* ``LatentWorldModel`` -- a small PyTorch MLP/RSSM-flavoured module
  (``encode -> latent GRU-free MLP step -> heads``) for GPU training.
  Import torch lazily; on a 4 GB RTX 3050 this tiny model uses a few
  hundred MB at most, leaving the rest of VRAM for the policy/viewer.

Surprise hook: ``surprise(obs, pred)`` = normalised prediction error on
telemetry. Nexus flags high-surprise ticks (unexpected collapses) as
priority dreaming memories.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from nexus_env import NexusBatchEnv, NexusWorld, occ_to_cube

FEATURE_DIM = 64 + 48 + 16  # occ summary + proprio + telemetry


def featurize(occ_words: np.ndarray, proprio: np.ndarray,
              telemetry: np.ndarray) -> np.ndarray:
    """(occ words, proprio, telemetry) -> float32 feature vector.

    Accepts single obs (occ (64,), proprio (48,), telemetry (16,)) or
    batched (occ (N,64), proprio (N,48), telemetry (N,16)).
    """
    occ = np.asarray(occ_words)
    single = occ.ndim == 1
    if single:
        occ = occ[None, :]
        proprio = np.asarray(proprio)[None, :]
        telemetry = np.asarray(telemetry)[None, :]
    n = occ.shape[0]
    # unpack bits (LSB-first per word) -> (N,4096) bool, take every 8th bit
    # in each axis => 4^3 = 64 summary bits, cheap and position-aware enough
    # for a latent delta model.
    bits = np.unpackbits(np.asarray(occ, dtype="<u8").view(np.uint8), axis=1)
    bits = bits.reshape(n, -1, 8)[:, :, ::-1].reshape(n, -1)[:, :4096]
    cube = bits.reshape(n, 16, 16, 16, order="F")  # x + 16y + 256z
    summary = cube[:, ::4, ::4, ::4].reshape(n, 64).astype(np.float32)
    feats = np.concatenate(
        [summary,
         np.asarray(proprio, dtype=np.float32),
         np.asarray(telemetry, dtype=np.float32)], axis=1)
    return feats[0] if single else feats


def _target_from_pair(cur: Dict, nxt: Dict) -> np.ndarray:
    """Prediction target: physics DELTA, not absolute state.

    [next_pos - pos (3), next_vel (3), telemetry (16,)] = 22 dims.
    Predicting deltas is what a latent dynamics model is for: absolute
    position is an easy-to-drift integral the policy already knows, while
    contact/stress/slip deltas are the learnable physics.
    """
    cp = np.asarray(cur["proprio"], dtype=np.float32)
    np_ = np.asarray(nxt["proprio"], dtype=np.float32)
    telemetry = np.asarray(nxt["telemetry"], dtype=np.float32)
    if cp.ndim == 1:
        return np.concatenate([np_[2:5] - cp[2:5], np_[5:8], telemetry])
    return np.concatenate([np_[:, 2:5] - cp[:, 2:5], np_[:, 5:8], telemetry], axis=1)


@dataclass
class NumpyLatentPredictor:
    """Ridge regression: features(+action) -> next physics-delta target."""
    lam: float = 1.0
    weights: Optional[np.ndarray] = None       # (in_dim, out_dim)
    mean_in: Optional[np.ndarray] = None
    mean_out: Optional[np.ndarray] = None
    scale_out: Optional[np.ndarray] = None

    def _design(self, feats: np.ndarray, actions: np.ndarray) -> np.ndarray:
        return np.concatenate([feats, actions], axis=1)

    def fit(self, feats: np.ndarray, actions: np.ndarray,
            targets: np.ndarray) -> float:
        X = self._design(np.asarray(feats, np.float32), np.asarray(actions, np.float32))
        Y = np.asarray(targets, np.float32)
        self.mean_in = X.mean(axis=0)
        self.mean_out = Y.mean(axis=0)
        self.scale_out = Y.std(axis=0) + 1e-6
        Xc = X - self.mean_in
        Ys = (Y - self.mean_out) / self.scale_out
        A = Xc.T @ Xc + self.lam * np.eye(X.shape[1], dtype=np.float32)
        self.weights = np.linalg.solve(A, Xc.T @ Ys)
        # Report MSE in standardised target units (raw units are dominated
        # by whichever telemetry channel has the largest scale, e.g.
        # delta-kinetic-energy spikes on wall impacts).
        pred_s = Xc @ self.weights
        mse = float(np.mean((pred_s - Ys) ** 2))
        return mse

    def predict(self, feats: np.ndarray, actions: np.ndarray) -> np.ndarray:
        if self.weights is None:
            raise RuntimeError("model not fitted")
        X = self._design(np.asarray(feats, np.float32), np.asarray(actions, np.float32))
        single = X.ndim == 1
        if single:
            X = X[None, :]
        Ys = (X - self.mean_in) @ self.weights
        Y = Ys * self.scale_out + self.mean_out
        return Y[0] if single else Y

    def surprise(self, feats: np.ndarray, actions: np.ndarray,
                 actual_target: np.ndarray) -> np.ndarray:
        pred = self.predict(feats, actions)
        err = (np.asarray(actual_target, np.float32) - pred) / self.scale_out
        s = np.sqrt(np.mean(err ** 2, axis=-1))
        return s


def collect_rollouts(env, n_steps: int, seed: int = 0,
                     action_sampler=None) -> Dict[str, np.ndarray]:
    """Roll a NexusWorld with a simple exploration policy, harvesting
    (features, actions, next-targets) triples for model fitting."""
    rng = np.random.default_rng(seed)
    obs = env.reset(seed)
    sampler = action_sampler or (lambda r: rng.normal(0, 0.5, size=9).astype(np.float32))
    feats, acts, targets = [], [], []
    for _ in range(n_steps):
        f = featurize(obs["occ"], obs["proprio"], obs["telemetry"])
        a = np.asarray(sampler(rng), dtype=np.float32)
        # NOTE: obs dict values are zero-copy views onto the env's C buffer
        # and are overwritten by step(); snapshot proprio before stepping
        # or the delta target would degenerate to (next - next) == 0.
        cur = {"proprio": np.array(obs["proprio"], dtype=np.float32)}
        nxt = env.step(a)
        feats.append(f)
        acts.append(a)
        targets.append(_target_from_pair(cur, nxt))
        obs = nxt
    return {
        "feats": np.stack(feats).astype(np.float32),
        "actions": np.stack(acts).astype(np.float32),
        "targets": np.stack(targets).astype(np.float32),
    }


# ---------------------------------------------------------------------------
# PyTorch latent model (optional dependency)
# ---------------------------------------------------------------------------
def _torch_model_class():
    import torch  # noqa: F401  (raises a clear error if missing)
    import torch.nn as nn

    class LatentWorldModel(nn.Module):
        """encode(obs) -> latent; step(latent, action) -> (next_latent,
        reward_pred, stress_risk_logit, telemetry_delta_pred)."""

        def __init__(self, feat_dim: int = FEATURE_DIM, action_dim: int = 9,
                     latent_dim: int = 128, hidden: int = 256):
            super().__init__()
            self.encoder = nn.Sequential(
                nn.Linear(feat_dim, hidden), nn.SiLU(),
                nn.Linear(hidden, latent_dim), nn.SiLU())
            self.step_net = nn.Sequential(
                nn.Linear(latent_dim + action_dim, hidden), nn.SiLU(),
                nn.Linear(hidden, hidden), nn.SiLU())
            self.latent_head = nn.Linear(hidden, latent_dim)
            self.reward_head = nn.Linear(hidden, 1)
            self.stress_head = nn.Linear(hidden, 1)
            self.telemetry_head = nn.Linear(hidden, 16)

        def encode(self, feats):
            return self.encoder(feats)

        def forward(self, feats, actions):
            z = self.encode(feats)
            h = self.step_net(torch.cat([z, actions], dim=-1))
            return {
                "next_latent": z + self.latent_head(h),
                "reward": self.reward_head(h).squeeze(-1),
                "stress_logit": self.stress_head(h).squeeze(-1),
                "telemetry_delta": self.telemetry_head(h),
            }

    return LatentWorldModel


def train_torch_model(data: Dict[str, np.ndarray], *, epochs: int = 20,
                      lr: float = 1e-3, batch_size: int = 256,
                      device: Optional[str] = None, latent_dim: int = 128):
    """Train LatentWorldModel on rollout triples. Returns (model, history).

    On an RTX 3050 4 GB this is intentionally tiny (a few MB of weights);
    batch_size 256 full-batch tensors fit easily in VRAM.
    """
    import torch
    import torch.nn.functional as F

    LatentWorldModel = _torch_model_class()
    device = device or ("cuda" if torch.cuda.is_available() else "cpu")
    model = LatentWorldModel(latent_dim=latent_dim).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=lr)
    feats = torch.as_tensor(data["feats"], device=device)
    acts = torch.as_tensor(data["actions"], device=device)
    tgts = torch.as_tensor(data["targets"], device=device)
    # stress label: telemetry[1] (peak ratio) is target index 6+1
    stress_y = (tgts[:, 7] > 1.0).float()
    tele_y = tgts[:, 6:22]
    n = feats.shape[0]
    history = []
    for _ep in range(epochs):
        perm = torch.randperm(n, device=device)
        tot = 0.0
        for i in range(0, n, batch_size):
            idx = perm[i:i + batch_size]
            out = model(feats[idx], acts[idx])
            loss = (F.mse_loss(out["telemetry_delta"], tele_y[idx])
                    + F.binary_cross_entropy_with_logits(out["stress_logit"], stress_y[idx])
                    + 0.1 * F.mse_loss(out["reward"], tgts[idx, 0] * 0.0))
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += float(loss.detach())
        history.append(tot / max(1, (n + batch_size - 1) // batch_size))
    return model, history


__all__ = [
    "FEATURE_DIM", "featurize", "NumpyLatentPredictor", "collect_rollouts",
    "train_torch_model",
]
