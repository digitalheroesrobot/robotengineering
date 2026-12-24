"""Optional OpenCV/PyTorch labs using student-defined, randomly initialized models.

Install optional packages separately:
    python -m pip install opencv-python torch

No pretrained weights, model hubs, or external inference services are used.
"""
import numpy as np


def inspect_image_with_opencv(path, low_threshold=60, high_threshold=140):
    """Load BGR with OpenCV and return RGB, grayscale, and Canny edge images."""
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError("Install opencv-python to run this optional lab") from exc
    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(str(path))
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, low_threshold, high_threshold)
    return {"rgb": rgb, "gray": gray, "edges": edges}


def build_student_mlp(input_dim, hidden_dim, output_dim):
    """Create a new PyTorch MLP; parameters use framework random initialization."""
    try:
        import torch
        from torch import nn
    except ImportError as exc:
        raise RuntimeError("Install PyTorch to run this optional lab") from exc

    class StudentMLP(nn.Module):
        def __init__(self):
            super().__init__()
            self.network = nn.Sequential(
                nn.Linear(input_dim, hidden_dim),
                nn.ReLU(),
                nn.Linear(hidden_dim, output_dim),
            )

        def forward(self, features):
            return self.network(features)

    return StudentMLP()


def train_student_classifier(model, features, labels, epochs=100, learning_rate=1e-3, device=None):
    """Train a student-defined classifier with an explicit supervised loop."""
    try:
        import torch
        from torch import nn
    except ImportError as exc:
        raise RuntimeError("Install PyTorch to run this optional lab") from exc
    x = torch.as_tensor(np.asarray(features), dtype=torch.float32)
    y = torch.as_tensor(np.asarray(labels), dtype=torch.long)
    if x.ndim != 2 or y.ndim != 1 or len(x) != len(y) or not len(y):
        raise ValueError("features must be NxD and labels must be a matching non-empty vector")
    if epochs < 1 or learning_rate <= 0:
        raise ValueError("epochs and learning_rate must be positive")
    selected_device = device or ("cuda" if torch.cuda.is_available() else "cpu")
    model = model.to(selected_device)
    x, y = x.to(selected_device), y.to(selected_device)
    optimizer = torch.optim.Adam(model.parameters(), lr=learning_rate)
    loss_fn = nn.CrossEntropyLoss()
    history = []
    for _ in range(int(epochs)):
        model.train()
        optimizer.zero_grad(set_to_none=True)
        logits = model(x)
        loss = loss_fn(logits, y)
        loss.backward()
        optimizer.step()
        history.append(float(loss.detach().cpu()))
    return model, np.asarray(history)


def build_student_attention(embed_dim, num_heads=1):
    """Create a custom multi-head self-attention block, not a pretrained module."""
    try:
        import torch
        from torch import nn
    except ImportError as exc:
        raise RuntimeError("Install PyTorch to run this optional lab") from exc
    if embed_dim < 1 or num_heads < 1 or embed_dim % num_heads:
        raise ValueError("embed_dim must be positive and divisible by num_heads")

    class StudentSelfAttention(nn.Module):
        def __init__(self):
            super().__init__()
            self.embed_dim = embed_dim
            self.num_heads = num_heads
            self.head_dim = embed_dim // num_heads
            self.query = nn.Linear(embed_dim, embed_dim)
            self.key = nn.Linear(embed_dim, embed_dim)
            self.value = nn.Linear(embed_dim, embed_dim)
            self.output = nn.Linear(embed_dim, embed_dim)

        def forward(self, tokens, padding_mask=None):
            batch, length, _ = tokens.shape
            def split_heads(layer):
                projected = layer(tokens)
                return projected.reshape(batch, length, self.num_heads, self.head_dim).transpose(1, 2)
            q, k, v = split_heads(self.query), split_heads(self.key), split_heads(self.value)
            scores = (q @ k.transpose(-2, -1)) / (self.head_dim ** 0.5)
            if padding_mask is not None:
                if padding_mask.shape != (batch, length):
                    raise ValueError("padding_mask must have shape (batch, sequence_length)")
                if torch.any(torch.all(padding_mask, dim=1)):
                    raise ValueError("each sequence must contain at least one unmasked token")
                scores = scores.masked_fill(padding_mask[:, None, None, :], float("-inf"))
            weights = torch.softmax(scores, dim=-1)
            attended = weights @ v
            merged = attended.transpose(1, 2).contiguous().reshape(batch, length, self.embed_dim)
            return self.output(merged), weights

    return StudentSelfAttention()
