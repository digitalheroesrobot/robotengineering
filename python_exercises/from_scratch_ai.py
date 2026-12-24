"""Transparent NumPy implementations for from-scratch AI/robotics exercises."""
import numpy as np


def _matrix_and_targets(features, targets):
    x = np.asarray(features, dtype=float)
    y = np.asarray(targets, dtype=float)
    if x.ndim != 2 or y.ndim not in (1, 2) or len(x) != len(y):
        raise ValueError("features must be NxD and targets must have matching N")
    if not len(x) or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)):
        raise ValueError("training data must be non-empty and finite")
    return x, y


def train_linear_regression(features, targets, learning_rate=0.05, epochs=500):
    """Batch gradient descent for y = Xw + b; returns w, b, loss history."""
    x, y = _matrix_and_targets(features, targets)
    if y.ndim != 1 or learning_rate <= 0 or epochs < 1:
        raise ValueError("targets must be 1D; learning_rate and epochs must be positive")
    w = np.zeros(x.shape[1], dtype=float)
    b = 0.0
    history = []
    for _ in range(int(epochs)):
        error = x @ w + b - y
        dw = (2.0 / len(y)) * (x.T @ error)
        db = 2.0 * float(np.mean(error))
        w -= learning_rate * dw
        b -= learning_rate * db
        history.append(float(np.mean(error ** 2)))
    return w, b, np.asarray(history)


def sigmoid(logits):
    z = np.asarray(logits, dtype=float)
    if not np.all(np.isfinite(z)):
        raise ValueError("logits must be finite")
    out = np.empty_like(z)
    positive = z >= 0
    out[positive] = 1.0 / (1.0 + np.exp(-z[positive]))
    exp_z = np.exp(z[~positive])
    out[~positive] = exp_z / (1.0 + exp_z)
    return out


def train_logistic_regression(features, labels, learning_rate=0.1, epochs=500, l2=0.0):
    """Binary logistic regression with batch gradient descent."""
    x, y = _matrix_and_targets(features, labels)
    y = y.reshape(-1)
    if np.any((y != 0) & (y != 1)) or learning_rate <= 0 or epochs < 1 or l2 < 0:
        raise ValueError("labels must be binary; invalid optimizer settings")
    w = np.zeros(x.shape[1], dtype=float)
    b = 0.0
    history = []
    for _ in range(int(epochs)):
        p = sigmoid(x @ w + b)
        error = p - y
        w -= learning_rate * ((x.T @ error) / len(y) + l2 * w)
        b -= learning_rate * float(np.mean(error))
        p = np.clip(sigmoid(x @ w + b), 1e-12, 1.0 - 1e-12)
        history.append(float(-np.mean(y * np.log(p) + (1-y) * np.log(1-p)) + 0.5*l2*np.sum(w*w)))
    return w, b, np.asarray(history)


def train_two_layer_mlp(features, labels, hidden_dim=16, learning_rate=0.05, epochs=500, seed=0):
    """Two-layer classifier with explicit NumPy backpropagation and SGD."""
    x, y = _matrix_and_targets(features, labels)
    y = y.reshape(-1).astype(int)
    if np.any(y < 0) or hidden_dim < 1 or learning_rate <= 0 or epochs < 1:
        raise ValueError("invalid labels or training parameters")
    classes = int(np.max(y)) + 1
    if classes < 2:
        raise ValueError("at least two classes are required")
    rng = np.random.default_rng(seed)
    w1 = rng.normal(0, np.sqrt(2/x.shape[1]), (x.shape[1], hidden_dim))
    b1 = np.zeros(hidden_dim)
    w2 = rng.normal(0, np.sqrt(2/hidden_dim), (hidden_dim, classes))
    b2 = np.zeros(classes)
    history = []
    rows = np.arange(len(y))
    for _ in range(int(epochs)):
        z1 = x @ w1 + b1
        h = np.maximum(z1, 0.0)
        logits = h @ w2 + b2
        shifted = logits - np.max(logits, axis=1, keepdims=True)
        probs = np.exp(shifted)
        probs /= np.sum(probs, axis=1, keepdims=True)
        loss = -np.mean(np.log(np.maximum(probs[rows, y], 1e-12)))
        dlogits = probs
        dlogits[rows, y] -= 1.0
        dlogits /= len(y)
        dw2 = h.T @ dlogits
        db2 = np.sum(dlogits, axis=0)
        dh = dlogits @ w2.T
        dz1 = dh * (z1 > 0.0)
        dw1 = x.T @ dz1
        db1 = np.sum(dz1, axis=0)
        w1 -= learning_rate * dw1
        b1 -= learning_rate * db1
        w2 -= learning_rate * dw2
        b2 -= learning_rate * db2
        history.append(float(loss))
    return {"w1": w1, "b1": b1, "w2": w2, "b2": b2, "loss": np.asarray(history)}


def predict_two_layer_mlp(model, features):
    x = np.asarray(features, dtype=float)
    if x.ndim != 2 or x.shape[1] != model["w1"].shape[0] or not np.all(np.isfinite(x)):
        raise ValueError("features must be finite NxD matching the model")
    hidden = np.maximum(x @ model["w1"] + model["b1"], 0.0)
    logits = hidden @ model["w2"] + model["b2"]
    logits -= np.max(logits, axis=1, keepdims=True)
    probs = np.exp(logits)
    return probs / np.sum(probs, axis=1, keepdims=True)


def conv2d_valid(image, kernel, stride=1):
    """Single-channel valid 2D convolution (cross-correlation convention)."""
    x, k = np.asarray(image, float), np.asarray(kernel, float)
    if x.ndim != 2 or k.ndim != 2 or not x.size or not k.size or stride < 1:
        raise ValueError("image/kernel must be non-empty 2D arrays and stride positive")
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(k)):
        raise ValueError("image and kernel must be finite")
    if k.shape[0] > x.shape[0] or k.shape[1] > x.shape[1]:
        raise ValueError("kernel cannot exceed image dimensions")
    oh = (x.shape[0] - k.shape[0]) // stride + 1
    ow = (x.shape[1] - k.shape[1]) // stride + 1
    out = np.empty((oh, ow), dtype=float)
    for row in range(oh):
        for col in range(ow):
            patch = x[row*stride:row*stride+k.shape[0], col*stride:col*stride+k.shape[1]]
            out[row, col] = np.sum(patch * k)
    return out


def scaled_dot_product_attention(query, key, value, mask=None):
    """Single-head attention with an optional True=masked boolean matrix."""
    q, k, v = (np.asarray(a, dtype=float) for a in (query, key, value))
    if q.ndim != 2 or k.ndim != 2 or v.ndim != 2 or q.shape[1] != k.shape[1] or k.shape[0] != v.shape[0]:
        raise ValueError("incompatible Q, K, V matrices")
    if not all(np.all(np.isfinite(a)) for a in (q, k, v)):
        raise ValueError("Q, K, V must be finite")
    scores = q @ k.T / np.sqrt(q.shape[1])
    if mask is not None:
        m = np.asarray(mask, dtype=bool)
        if m.shape != scores.shape or np.any(np.all(m, axis=1)):
            raise ValueError("mask must match scores and leave each row unmasked")
        scores = np.where(m, -np.inf, scores)
    maximum = np.max(scores, axis=1, keepdims=True)
    weights = np.exp(scores - maximum)
    weights /= np.sum(weights, axis=1, keepdims=True)
    return weights @ v, weights
