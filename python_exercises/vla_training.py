"""Reusable training/evaluation helpers; data collection and robot control are separate."""
from __future__ import annotations

import random
from pathlib import Path
import numpy as np
import torch
from torch.utils.data import Dataset, DataLoader

from vla_dataset import VLADataset
from vla_tokenizer import VocabularyTokenizer
from vla_model import FromScratchVLAPolicy, vla_loss


def set_seed(seed: int = 7) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


class VLAExampleDataset(Dataset):
    def __init__(self, dataset_root, indexes, tokenizer, image_size=128, max_tokens=64):
        self.source = VLADataset(dataset_root)
        self.indexes = list(indexes)
        self.tokenizer = tokenizer
        self.image_size = image_size
        self.max_tokens = max_tokens
        if not self.indexes:
            raise ValueError("dataset split is empty")

    def __len__(self):
        return len(self.indexes)

    def __getitem__(self, item):
        row = self.source[self.indexes[item]]
        image = self.source.load_image(self.indexes[item], color="RGB")
        import cv2
        image = cv2.resize(image, (self.image_size, self.image_size), interpolation=cv2.INTER_AREA)
        image = torch.from_numpy(np.ascontiguousarray(image.transpose(2, 0, 1))).float() / 255.0
        tokens = self.tokenizer.encode(row.instruction, self.max_tokens)
        tokens = tokens + [0] * (self.max_tokens - len(tokens))
        state = np.asarray(row.joint_positions_rad + row.current_tcp_position_m +
                           row.current_tcp_quaternion_xyzw, dtype=np.float32)
        target_delta = np.asarray(row.target_tcp_position_m, dtype=np.float32) - np.asarray(
            row.current_tcp_position_m, dtype=np.float32)
        return {
            "image": image,
            "tokens": torch.tensor(tokens, dtype=torch.long),
            "state": torch.from_numpy(state),
            "position_delta": torch.from_numpy(target_delta),
            "quaternion": torch.tensor(row.target_tcp_quaternion_xyzw, dtype=torch.float32),
            "phase": torch.tensor(row.target_phase, dtype=torch.long),
        }


def build_model(dataset_root, indexes, tokenizer, device="cpu", **model_kwargs):
    source = VLADataset(dataset_root)
    state_dim = len(source[indexes[0]].joint_positions_rad) + 7
    model = FromScratchVLAPolicy(tokenizer.vocabulary_size, state_dim, **model_kwargs)
    return model.to(device)


def train_epoch(model, loader, optimizer, device="cpu"):
    model.train()
    total = 0.0
    count = 0
    for batch in loader:
        images = batch["image"].to(device)
        tokens = batch["tokens"].to(device)
        state = batch["state"].to(device)
        targets = [batch[key].to(device) for key in ("position_delta", "quaternion", "phase")]
        optimizer.zero_grad(set_to_none=True)
        prediction = model(images, tokens, state)
        loss, _ = vla_loss(prediction, *targets)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), max_norm=1.0)
        optimizer.step()
        total += float(loss.detach()) * images.shape[0]
        count += images.shape[0]
    return total / max(count, 1)


@torch.no_grad()
def evaluate_loss(model, loader, device="cpu"):
    model.eval()
    total = 0.0
    count = 0
    for batch in loader:
        images, tokens, state = (batch[key].to(device) for key in ("image", "tokens", "state"))
        targets = [batch[key].to(device) for key in ("position_delta", "quaternion", "phase")]
        prediction = model(images, tokens, state)
        loss, _ = vla_loss(prediction, *targets)
        total += float(loss) * images.shape[0]
        count += images.shape[0]
    return total / max(count, 1)


def save_checkpoint(path, model, tokenizer, epoch, metrics):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    torch.save({
        "model_state_dict": model.state_dict(),
        "vocabulary": tokenizer.token_to_id,
        "epoch": int(epoch),
        "metrics": dict(metrics),
    }, path)
