"""From-scratch multimodal VLA baseline.

The CNN, token embedding, attention, fusion, and prediction heads are initialized
from scratch. This model proposes Cartesian targets; it is not a robot controller.
"""
from __future__ import annotations

try:
    import torch
    from torch import nn
    import torch.nn.functional as F
except ImportError as exc:  # pragma: no cover - depends on optional extra
    raise ImportError("Install PyTorch to use vla_model.py") from exc


class VisualEncoder(nn.Module):
    """Compact CNN for normalized RGB images in NCHW layout."""

    def __init__(self, output_dim: int = 128):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(3, 32, kernel_size=5, stride=2, padding=2), nn.GELU(),
            nn.Conv2d(32, 64, kernel_size=3, stride=2, padding=1), nn.GELU(),
            nn.Conv2d(64, 96, kernel_size=3, stride=2, padding=1), nn.GELU(),
            nn.AdaptiveAvgPool2d((1, 1)), nn.Flatten(),
            nn.Linear(96, output_dim), nn.LayerNorm(output_dim),
        )

    def forward(self, image):
        return self.features(image)


class SelfAttention(nn.Module):
    """Multi-head self-attention written explicitly for instructional purposes."""

    def __init__(self, dim: int, heads: int = 4, dropout: float = 0.0):
        super().__init__()
        if dim % heads:
            raise ValueError("dim must be divisible by heads")
        self.heads = heads
        self.head_dim = dim // heads
        self.qkv = nn.Linear(dim, dim * 3)
        self.output = nn.Linear(dim, dim)
        self.dropout = nn.Dropout(dropout)

    def forward(self, x, padding_mask=None):
        batch, length, dim = x.shape
        qkv = self.qkv(x).view(batch, length, 3, self.heads, self.head_dim)
        query, key, value = qkv.permute(2, 0, 3, 1, 4).unbind(0)
        scores = (query @ key.transpose(-2, -1)) / (self.head_dim ** 0.5)
        if padding_mask is not None:
            scores = scores.masked_fill(padding_mask[:, None, None, :], -1e4)
        weights = self.dropout(torch.softmax(scores, dim=-1))
        attended = (weights @ value).transpose(1, 2).contiguous().view(batch, length, dim)
        return self.output(attended)


class TransformerBlock(nn.Module):
    def __init__(self, dim: int = 128, heads: int = 4, dropout: float = 0.0):
        super().__init__()
        self.norm1 = nn.LayerNorm(dim)
        self.attention = SelfAttention(dim, heads, dropout)
        self.norm2 = nn.LayerNorm(dim)
        self.mlp = nn.Sequential(nn.Linear(dim, dim * 4), nn.GELU(),
                                 nn.Dropout(dropout), nn.Linear(dim * 4, dim))
        self.dropout = nn.Dropout(dropout)

    def forward(self, x, padding_mask=None):
        x = x + self.dropout(self.attention(self.norm1(x), padding_mask))
        return x + self.dropout(self.mlp(self.norm2(x)))


class FromScratchVLAPolicy(nn.Module):
    """Fuse one image, tokenized instruction, and measured robot state."""

    def __init__(self, vocabulary_size: int, robot_state_dim: int,
                 dim: int = 128, heads: int = 4, layers: int = 2,
                 max_tokens: int = 64, dropout: float = 0.1):
        super().__init__()
        if vocabulary_size < 4 or robot_state_dim < 1:
            raise ValueError("vocabulary_size >= 4 and robot_state_dim >= 1 required")
        self.max_tokens = max_tokens
        self.visual = VisualEncoder(dim)
        self.token_embedding = nn.Embedding(vocabulary_size, dim, padding_idx=0)
        self.position_embedding = nn.Embedding(max_tokens, dim)
        self.robot_encoder = nn.Sequential(nn.Linear(robot_state_dim, dim), nn.GELU(),
                                           nn.Linear(dim, dim), nn.LayerNorm(dim))
        self.blocks = nn.ModuleList(
            TransformerBlock(dim, heads, dropout) for _ in range(layers)
        )
        self.fusion = nn.Sequential(nn.Linear(dim * 3, dim), nn.GELU(),
                                    nn.LayerNorm(dim), nn.Dropout(dropout))
        self.position_head = nn.Linear(dim, 3)
        self.quaternion_head = nn.Linear(dim, 4)
        self.phase_head = nn.Linear(dim, 2)

    def forward(self, images, token_ids, robot_state):
        if token_ids.shape[1] > self.max_tokens:
            raise ValueError("token sequence exceeds max_tokens")
        batch, length = token_ids.shape
        positions = torch.arange(length, device=token_ids.device).unsqueeze(0)
        text = self.token_embedding(token_ids) + self.position_embedding(positions)
        padding_mask = token_ids.eq(0)
        for block in self.blocks:
            text = block(text, padding_mask)
        valid = (~padding_mask).unsqueeze(-1)
        text_summary = (text * valid).sum(dim=1) / valid.sum(dim=1).clamp_min(1)
        image_features = self.visual(images)
        state_features = self.robot_encoder(robot_state)
        fused = self.fusion(torch.cat((image_features, text_summary, state_features), dim=-1))
        quaternion = self.quaternion_head(fused)
        quaternion = F.normalize(quaternion, p=2, dim=-1, eps=1e-8)
        return {
            "position_delta_m": self.position_head(fused),
            "quaternion_xyzw": quaternion,
            "phase_logits": self.phase_head(fused),
        }


def vla_loss(prediction, target_position_delta_m, target_quaternion_xyzw,
             target_phase, orientation_weight: float = 1.0, phase_weight: float = 0.2):
    """Position regression + sign-invariant quaternion loss + phase classification."""
    position = F.smooth_l1_loss(prediction["position_delta_m"], target_position_delta_m)
    pred_q = F.normalize(prediction["quaternion_xyzw"], dim=-1)
    target_q = F.normalize(target_quaternion_xyzw, dim=-1)
    dot = torch.sum(pred_q * target_q, dim=-1).abs().clamp(max=1.0)
    orientation = (1.0 - dot).mean()
    phase = F.cross_entropy(prediction["phase_logits"], target_phase.long())
    total = position + orientation_weight * orientation + phase_weight * phase
    return total, {"position": position.detach(), "orientation": orientation.detach(),
                   "phase": phase.detach()}
