"""NumPy-only educational labs for 2026 robotics and AI foundations."""
import json
import math
import numpy as np


def softmax(logits):
    x = np.asarray(logits, dtype=float)
    if x.ndim < 1 or x.shape[-1] < 1 or not np.all(np.isfinite(x)):
        raise ValueError("logits must be finite and have a non-empty class dimension")
    z = x - np.max(x, axis=-1, keepdims=True)
    e = np.exp(z)
    return e / np.sum(e, axis=-1, keepdims=True)


def scaled_dot_product_attention(query, key, value, mask=None):
    q, k, v = (np.asarray(x, dtype=float) for x in (query, key, value))
    if q.ndim != 2 or k.ndim != 2 or v.ndim != 2:
        raise ValueError("Q, K, V must be 2D arrays")
    if q.shape[1] != k.shape[1] or k.shape[0] != v.shape[0]:
        raise ValueError("incompatible Q, K, V dimensions")
    if not all(np.all(np.isfinite(x)) for x in (q, k, v)):
        raise ValueError("Q, K, V must be finite")
    scores = q @ k.T / math.sqrt(q.shape[1])
    if mask is not None:
        m = np.asarray(mask, dtype=bool)
        if m.shape != scores.shape or np.any(np.all(m, axis=1)):
            raise ValueError("mask must match attention scores and leave each row unmasked")
        scores = np.where(m, -np.inf, scores)
    # Masked scores contain -inf by design; normalize them without passing
    # those sentinel values through softmax(), which correctly rejects non-finite input.
    row_max = np.max(scores, axis=1, keepdims=True)
    exp_scores = np.exp(scores - row_max)
    weights = exp_scores / np.sum(exp_scores, axis=1, keepdims=True)
    return weights @ v, weights


def split_by_episode(episode_ids, train_fraction=0.8, seed=0):
    ids = np.asarray(episode_ids)
    if ids.ndim != 1 or len(ids) < 2 or not 0.0 < train_fraction < 1.0:
        raise ValueError("need at least two episode IDs and a fraction between 0 and 1")
    unique = np.unique(ids)
    if len(unique) < 2:
        raise ValueError("at least two distinct episodes are required")
    rng = np.random.default_rng(seed)
    shuffled = rng.permutation(unique)
    n_train = min(len(unique)-1, max(1, int(round(len(unique)*train_fraction))))
    train_ids = shuffled[:n_train]
    test_ids = shuffled[n_train:]
    train = np.flatnonzero(np.isin(ids, train_ids))
    test = np.flatnonzero(np.isin(ids, test_ids))
    return train, test


def classification_metrics(probabilities, labels):
    p = np.asarray(probabilities, dtype=float)
    y = np.asarray(labels, dtype=int)
    if p.ndim != 2 or y.shape != (len(p),) or not len(y):
        raise ValueError("expected NxC probabilities and N labels")
    if not np.all(np.isfinite(p)) or np.any(p < 0) or not np.allclose(p.sum(axis=1), 1, atol=1e-6):
        raise ValueError("each probability row must be finite, nonnegative, and sum to one")
    if np.any(y < 0) or np.any(y >= p.shape[1]):
        raise ValueError("label outside class range")
    pred = np.argmax(p, axis=1)
    return {
        "accuracy": float(np.mean(pred == y)),
        "cross_entropy": float(-np.mean(np.log(np.maximum(p[np.arange(len(y)), y], 1e-12)))),
        "predictions": pred,
    }


def expected_calibration_error(probabilities, labels, bins=10):
    p = np.asarray(probabilities, dtype=float)
    y = np.asarray(labels, dtype=int)
    if p.ndim != 2 or y.shape != (len(p),) or len(y) == 0 or bins < 1:
        raise ValueError("invalid probabilities, labels, or bin count")
    if not np.all(np.isfinite(p)) or np.any(p < 0) or not np.allclose(p.sum(axis=1), 1, atol=1e-6):
        raise ValueError("invalid probability rows")
    conf = np.max(p, axis=1)
    correct = (np.argmax(p, axis=1) == y).astype(float)
    edges = np.linspace(0., 1., bins+1)
    ece = 0.
    for i in range(bins):
        selected = (conf >= edges[i]) & ((conf < edges[i+1]) if i < bins-1 else (conf <= edges[i+1]))
        if np.any(selected):
            ece += np.mean(selected) * abs(np.mean(correct[selected])-np.mean(conf[selected]))
    return float(ece)


def kalman_filter_1d(measurements, process_variance, measurement_variance, initial_state=0., initial_variance=1.):
    z = np.asarray(measurements, dtype=float)
    vals = [process_variance, measurement_variance, initial_state, initial_variance]
    if z.ndim != 1 or not np.all(np.isfinite(z)) or not np.all(np.isfinite(vals)):
        raise ValueError("measurements and parameters must be finite")
    if process_variance < 0 or measurement_variance <= 0 or initial_variance < 0:
        raise ValueError("invalid variance")
    x, p = float(initial_state), float(initial_variance)
    estimates = []
    for measurement in z:
        p = p + process_variance
        gain = p / (p + measurement_variance)
        x = x + gain * (measurement - x)
        p = (1. - gain) * p
        estimates.append((x, p))
    return np.asarray(estimates, dtype=float).reshape(-1, 2)


def ddpm_reverse_mean(x_t, predicted_noise, beta_t, alpha_bar_t):
    """One DDPM reverse conditional-mean term; omits stochastic variance/noise."""
    x, eps = np.asarray(x_t, float), np.asarray(predicted_noise, float)
    if x.shape != eps.shape or not np.all(np.isfinite(x)) or not np.all(np.isfinite(eps)):
        raise ValueError("x_t and predicted_noise must be matching finite arrays")
    if not 0. < beta_t < 1. or not 0. < alpha_bar_t < 1.:
        raise ValueError("beta_t and alpha_bar_t must lie strictly between zero and one")
    alpha_t = 1. - beta_t
    return (x - (beta_t / math.sqrt(1. - alpha_bar_t)) * eps) / math.sqrt(alpha_t)


def domain_randomize(rng, lower, upper, count):
    lo, hi = np.asarray(lower, float), np.asarray(upper, float)
    if lo.shape != hi.shape or lo.ndim != 1 or not len(lo) or not np.all(np.isfinite(lo)) or not np.all(np.isfinite(hi)):
        raise ValueError("bounds must be matching finite vectors")
    if np.any(lo > hi) or count < 1:
        raise ValueError("invalid bounds or sample count")
    return rng.uniform(lo, hi, size=(int(count), len(lo)))


def validate_vla_command(payload, allowed_tasks):
    """Parse a strict proposal schema; this function never executes a robot command."""
    try:
        obj = json.loads(payload) if isinstance(payload, str) else dict(payload)
    except (TypeError, ValueError) as exc:
        raise ValueError("invalid JSON command proposal") from exc
    required = {"task", "frame_id", "timestamp", "actions", "units"}
    if set(obj) != required:
        raise ValueError("command must contain exactly the required fields")
    if obj["task"] not in set(allowed_tasks):
        raise ValueError("task is not allowlisted")
    if not isinstance(obj["frame_id"], str) or not obj["frame_id"].strip():
        raise ValueError("frame_id is required")
    if not isinstance(obj["units"], str) or not obj["units"].strip():
        raise ValueError("units are required")
    if not isinstance(obj["timestamp"], (int, float)) or not math.isfinite(obj["timestamp"]):
        raise ValueError("timestamp must be finite")
    actions = np.asarray(obj["actions"], dtype=float)
    if actions.ndim != 2 or actions.shape[0] < 1 or actions.shape[1] < 1 or not np.all(np.isfinite(actions)):
        raise ValueError("actions must be a non-empty finite 2D array")
    result = dict(obj)
    result["actions"] = actions
    return result


def validate_action_chunk(actions, lower, upper, max_delta):
    a, lo, hi = np.asarray(actions, float), np.asarray(lower, float), np.asarray(upper, float)
    if a.ndim != 2 or lo.shape != (a.shape[1],) or hi.shape != lo.shape:
        raise ValueError("action chunk and limit dimensions do not match")
    if not np.all(np.isfinite(a)) or not np.all(np.isfinite(lo)) or not np.all(np.isfinite(hi)):
        raise ValueError("actions and limits must be finite")
    if np.any(lo > hi) or max_delta <= 0:
        raise ValueError("invalid limits or max_delta")
    if np.any(a < lo) or np.any(a > hi):
        raise ValueError("action chunk violates position limits")
    if len(a) > 1 and np.any(np.abs(np.diff(a, axis=0)) > max_delta):
        raise ValueError("action chunk violates per-step delta limits")
    return a.copy()


def autonomy_metrics(successes, latencies_ms, failures):
    s = np.asarray(successes, dtype=bool)
    t = np.asarray(latencies_ms, dtype=float)
    f = list(failures)
    if s.ndim != 1 or t.shape != s.shape or not len(s) or not np.all(np.isfinite(t)) or np.any(t < 0):
        raise ValueError("need matching non-empty success and latency arrays")
    counts = {}
    for item in f:
        counts[str(item)] = counts.get(str(item), 0) + 1
    return {
        "success_rate": float(np.mean(s)),
        "latency_ms_mean": float(np.mean(t)),
        "latency_ms_p95": float(np.percentile(t, 95)),
        "failure_counts": counts,
    }


def demo():
    q = np.array([[1., 0.], [0., 1.]])
    k = np.array([[1., 0.], [0., 1.], [1., 1.]])
    v = np.array([[1., 0.], [0., 1.], [1., 1.]])
    output, weights = scaled_dot_product_attention(q, k, v)
    print("attention weights:\\n", weights)
    print("attention output:\\n", output)
    train, test = split_by_episode(["ep1", "ep1", "ep2", "ep2", "ep3", "ep3"], seed=7)
    print("episode split indices:", train, test)
    print("Kalman estimates:\\n", kalman_filter_1d([1., 1.2, .9], .01, .1))
    print("domain samples:\\n", domain_randomize(np.random.default_rng(7), [.8, .1], [1.2, .3], 4))
    print("autonomy metrics:", autonomy_metrics([1, 1, 0, 1], [10, 12, 80, 14], ["timeout"]))


if __name__ == "__main__":
    demo()
