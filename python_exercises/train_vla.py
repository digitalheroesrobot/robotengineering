"""Train the educational VLA baseline from a JSONL demonstration dataset."""
from __future__ import annotations
import argparse
from pathlib import Path
import json
import torch
from torch.utils.data import DataLoader
from vla_dataset import VLADataset, split_by_episode
from vla_tokenizer import VocabularyTokenizer
from vla_training import VLAExampleDataset, build_model, set_seed, train_epoch, evaluate_loss, save_checkpoint
from vla_evaluate import evaluate_cartesian

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", required=True)
    parser.add_argument("--output", default="artifacts/vla_baseline.pt")
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--batch-size", type=int, default=16)
    parser.add_argument("--learning-rate", type=float, default=1e-3)
    parser.add_argument("--image-size", type=int, default=128)
    parser.add_argument("--max-tokens", type=int, default=64)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    if args.epochs < 1 or args.batch_size < 1 or args.learning_rate <= 0:
        parser.error("epochs and batch-size must be positive; learning-rate must be > 0")
    set_seed(args.seed)
    source = VLADataset(args.dataset)
    splits = split_by_episode(source.rows, seed=args.seed)
    tokenizer = VocabularyTokenizer().fit(source[i].instruction for i in splits["train"])
    common = dict(dataset_root=args.dataset, tokenizer=tokenizer,
                  image_size=args.image_size, max_tokens=args.max_tokens)
    train_data = VLAExampleDataset(indexes=splits["train"], **common)
    validation_data = VLAExampleDataset(indexes=splits["validation"], **common)
    test_data = VLAExampleDataset(indexes=splits["test"], **common)
    train_loader = DataLoader(train_data, batch_size=args.batch_size, shuffle=True)
    validation_loader = DataLoader(validation_data, batch_size=args.batch_size)
    test_loader = DataLoader(test_data, batch_size=args.batch_size)
    device = torch.device(args.device)
    model = build_model(args.dataset, splits["train"], tokenizer, device=device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.learning_rate)
    best_validation, best_epoch = float("inf"), 0
    for epoch in range(1, args.epochs + 1):
        train_loss = train_epoch(model, train_loader, optimizer, device)
        validation_loss = evaluate_loss(model, validation_loader, device)
        print(f"epoch={epoch:03d} train_loss={train_loss:.6f} validation_loss={validation_loss:.6f}")
        if validation_loss < best_validation:
            best_validation, best_epoch = validation_loss, epoch
            save_checkpoint(args.output, model, tokenizer, epoch, {
                "train_loss": train_loss, "validation_loss": validation_loss, "seed": args.seed})
    checkpoint = torch.load(args.output, map_location=device, weights_only=False)
    model.load_state_dict(checkpoint["model_state_dict"])
    metrics = evaluate_cartesian(model, test_loader, device)
    report = {"best_epoch": best_epoch, "best_validation_loss": best_validation,
              "held_out_test": metrics, "split_episode_counts": {
                  key: len({source[i].episode_id for i in indexes}) for key, indexes in splits.items()}}
    report_path = Path(args.output).with_suffix(".metrics.json")
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))

if __name__ == "__main__":
    main()
