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

import heapq
import math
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
        feats = np.asarray(feats, np.float32)
        actions = np.asarray(actions, np.float32)
        if feats.ndim == 1:
            feats = feats[None, :]
        if actions.ndim == 1:
            actions = actions[None, :]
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
        single = np.asarray(feats).ndim == 1
        X = self._design(feats, actions)
        Ys = (X - self.mean_in) @ self.weights
        Y = Ys * self.scale_out + self.mean_out
        return Y[0] if single else Y

    def surprise(self, feats: np.ndarray, actions: np.ndarray,
                 actual_target: np.ndarray) -> np.ndarray:
        pred = self.predict(feats, actions)
        err = (np.asarray(actual_target, np.float32) - pred) / self.scale_out
        s = np.sqrt(np.mean(err ** 2, axis=-1))
        return s


# ---------------------------------------------------------------------------
# Prediction-error surprise monitor (v3.3.1)
# ---------------------------------------------------------------------------
# SEMANTICS (important): "surprise" here is *prediction error* -- how far
# the world model's predicted physics delta was from what actually
# happened (a collapse the model did not foresee). It is deliberately
# NOT state-hash divergence: a hash mismatch between a replay/audit and
# the live world is a *determinism bug* (engine defect, corrupted file,
# seed/config drift) and must be asserted/dumped strictly -- see
# check_hash()/assert_hash_equal() below and nexus_world_replay_verify.
# Surprise events feed Nexus's dreaming priority queue; hash mismatches
# feed the determinism alert log. Never mix the two channels.
#
# Feature channels are the physics-native telemetry the engine already
# emits: peak stress ratio, centre-of-mass margin, enclosure score and
# energy delta (the collapse precursors), plus an optional caller-
# supplied latent prediction-error norm (e.g. from the torch model's
# latent head). Errors are z-scored per channel by running RMS, combined
# into one score, and flagged when they exceed an adaptive threshold
# (EMA mean + k*std of the score stream itself).

# telemetry indices (see NexusObs.telemetry in nexus_world.h)
_TELE_IDX = {"peak_stress": 1, "enclosure": 2, "energy_delta": 4,
             "com_margin": 5}
# prediction-target indices (target = [pos_delta(3), vel(3), telemetry(16)])
_TGT_IDX = {"peak_stress": 7, "enclosure": 8, "energy_delta": 10,
            "com_margin": 11}
_SURPRISE_FEATURES = ("peak_stress", "com_margin", "enclosure",
                      "energy_delta", "latent")
_SURPRISE_WEIGHTS = {"peak_stress": 2.0, "com_margin": 1.5,
                     "enclosure": 1.0, "energy_delta": 1.0, "latent": 1.5}


@dataclass
class SurpriseEvent:
    tick: int
    score: float
    threshold: float
    features: Dict[str, float]  # raw |error| per channel this tick
    reason: str                 # dominant contributing channel


def _pair_features(pred, act, kind: str, latent_err: float) -> Dict[str, float]:
    idx = _TGT_IDX if kind == "target" else _TELE_IDX
    pred = np.asarray(pred, dtype=np.float64).reshape(-1)
    act = np.asarray(act, dtype=np.float64).reshape(-1)
    out = {name: float(abs(act[i] - pred[i])) for name, i in idx.items()}
    out["latent"] = float(abs(latent_err))
    return out


class SurpriseMonitor:
    """Adaptive prediction-error monitor -> dreaming priority queue.

    Feed it every tick with the model's prediction and the actual
    outcome (target-space or telemetry-space), or with a precomputed
    score. Returns a SurpriseEvent (and enqueues it, highest score =
    highest dreaming priority) when the weighted z-score exceeds the
    adaptive threshold mean + k*std of the score stream.

    Hashes are never an input: prediction == actual is never surprising
    whatever the state hash did, and a hash mismatch is routed to the
    determinism alert log (check_hash), never to this queue.
    """

    def __init__(self, warmup: int = 200, k: float = 6.0,
                 alpha: float = 0.02, queue_max: int = 1024,
                 weights: Optional[Dict[str, float]] = None):
        self.warmup = int(warmup)
        self.k = float(k)
        self.alpha = float(alpha)
        self.queue_max = int(queue_max)
        self.weights = dict(_SURPRISE_WEIGHTS)
        if weights:
            self.weights.update(weights)
        self._samples = 0
        self._flagged = 0
        self._f_mean: Dict[str, float] = {}
        self._f_sq: Dict[str, float] = {}
        self._s_mean = 0.0
        self._s_sq = 0.0
        self._queue: list = []          # min-heap by (score, seq)
        self._seq = 0
        self.alerts: list = []          # determinism alerts (hash class)

    # -- scoring ---------------------------------------------------------
    def _score(self, feats: Dict[str, float]) -> Tuple[float, Dict[str, float]]:
        num = 0.0
        den = 0.0
        zs: Dict[str, float] = {}
        for name in _SURPRISE_FEATURES:
            err = float(feats.get(name, 0.0))
            rms = math.sqrt(self._f_sq.get(name, 0.0)) if name in self._f_sq else 0.0
            z = err / (rms + 1e-9) if rms > 0.0 else (0.0 if err == 0.0 else 10.0)
            z = min(z, 1e4)
            zs[name] = z
            w = self.weights.get(name, 0.0)
            num += w * z * z
            den += w
        score = math.sqrt(num / den) if den > 0 else 0.0
        return score, zs

    def _threshold(self) -> float:
        var = max(self._s_sq - self._s_mean * self._s_mean, 0.0)
        std = math.sqrt(var)
        return self._s_mean + self.k * max(std, 0.1 * abs(self._s_mean), 1e-9)

    def observe(self, tick: int, predicted=None, actual=None, *,
                score: Optional[float] = None,
                predicted_telemetry=None, actual_telemetry=None,
                latent_err: float = 0.0) -> Optional[SurpriseEvent]:
        """Score one tick; returns (and queues) an event iff flagged."""
        if score is not None:
            feats = {"latent": float(abs(latent_err))}
            sc, zs = float(score), {}
        elif predicted is not None and actual is not None:
            feats = _pair_features(predicted, actual, "target", latent_err)
            sc, zs = self._score(feats)
        elif predicted_telemetry is not None and actual_telemetry is not None:
            feats = _pair_features(predicted_telemetry, actual_telemetry,
                                   "telemetry", latent_err)
            sc, zs = self._score(feats)
        else:
            raise ValueError(
                "observe needs score=, (predicted, actual), or "
                "(predicted_telemetry, actual_telemetry)")
        thr = self._threshold()
        event = None
        if self._samples > self.warmup and sc > thr:
            reason = "score"
            if zs:
                reason = max(zs, key=lambda n: self.weights.get(n, 0.0) * zs[n] ** 2)
                reason = f"{reason} z={zs[reason]:.1f}"
            event = SurpriseEvent(tick=int(tick), score=sc, threshold=thr,
                                  features=dict(feats), reason=reason)
            self._flagged += 1
            self._seq += 1
            heapq.heappush(self._queue, (sc, self._seq, event))
            while len(self._queue) > self.queue_max:
                heapq.heappop(self._queue)  # evict lowest priority
        # Update running stats AFTER the flag decision -- and only for
        # unflagged samples: letting flagged outliers into the EMA would
        # inflate the threshold and mask the next anomaly (classic
        # detector poisoning). Gradual regime drift still adapts via
        # the unflagged stream.
        a = self.alpha
        if event is not None:
            self._samples += 1
            return event
        if self._samples == 0:
            for n in _SURPRISE_FEATURES:
                self._f_mean[n] = feats.get(n, 0.0)
                self._f_sq[n] = feats.get(n, 0.0) ** 2
            self._s_mean, self._s_sq = sc, sc * sc
        else:
            for n in _SURPRISE_FEATURES:
                e = feats.get(n, 0.0)
                self._f_mean[n] += a * (e - self._f_mean[n])
                self._f_sq[n] += a * (e * e - self._f_sq[n])
            self._s_mean += a * (sc - self._s_mean)
            self._s_sq += a * (sc * sc - self._s_sq)
        self._samples += 1
        return event

    def observe_from_predictor(self, predictor, feats, action,
                               actual_target, tick: int, *,
                               latent_err: float = 0.0) -> Optional[SurpriseEvent]:
        """NumpyLatentPredictor convenience path (target-space pair)."""
        pred = predictor.predict(feats, action)
        return self.observe(tick, predicted=pred, actual=actual_target,
                            latent_err=latent_err)

    # -- dreaming priority queue ------------------------------------------
    def __len__(self) -> int:
        return len(self._queue)

    def drain(self, max_items: Optional[int] = None) -> list:
        """Pop up to max_items events, highest surprise first."""
        ordered = sorted(self._queue, key=lambda t: -t[0])
        take = ordered if max_items is None else ordered[:int(max_items)]
        if max_items is None:
            self._queue = []
        else:
            rest = ordered[int(max_items):]
            self._queue = [(sc, sq, ev) for (sc, sq, ev) in rest]
            heapq.heapify(self._queue)
        return [ev for (_sc, _sq, ev) in take]

    def peek(self, n: int = 1) -> list:
        ordered = sorted(self._queue, key=lambda t: -t[0])
        return [ev for (_s, _q, ev) in ordered[:n]]

    def stats(self) -> Dict:
        return {
            "samples": self._samples,
            "warmup_remaining": max(0, self.warmup - self._samples),
            "flagged_total": self._flagged,
            "queued": len(self._queue),
            "score_mean": self._s_mean,
            "score_threshold": self._threshold(),
            "determinism_alerts": len(self.alerts),
        }

    # -- determinism channel (hash class -- NOT surprise) ------------------
    def record_alert(self, tick, expected, actual, context: str = "") -> dict:
        alert = {"tick": tick, "expected": expected, "actual": actual,
                 "context": context}
        self.alerts.append(alert)
        return alert

    def check_hash(self, expected, actual, tick, *, strict: bool = False,
                   context: str = "") -> bool:
        """Compare an audited hash pair. Mismatch = determinism bug:
        recorded as an alert (and raised when strict), NEVER queued as
        a dreaming/surprise memory."""
        if int(expected) == int(actual):
            return True
        self.record_alert(tick, int(expected), int(actual), context)
        if strict:
            raise AssertionError(
                f"determinism hash mismatch at tick {tick} ({context}): "
                f"expected {int(expected):#018x}, actual {int(actual):#018x}. "
                f"This is an engine/replay integrity bug, not a learnable "
                f"event -- dump the flight recorder and investigate.")
        return False


def assert_hash_equal(expected, actual, tick, context: str = "") -> bool:
    """Module-level strict audit helper (tests / flight recorder)."""
    if int(expected) == int(actual):
        return True
    raise AssertionError(
        f"determinism hash mismatch at tick {tick} ({context}): "
        f"expected {int(expected):#018x}, actual {int(actual):#018x}. "
        f"Treat as an engine bug: dump seed + action log and replay.")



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
    "train_torch_model", "SurpriseMonitor", "SurpriseEvent",
    "assert_hash_equal",
]
