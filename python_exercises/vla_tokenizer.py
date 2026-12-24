"""Small deterministic tokenizer for the course's constrained task grammar."""
from __future__ import annotations

import re
from collections import Counter
from typing import Iterable

PAD = "<pad>"
UNK = "<unk>"
BOS = "<bos>"
EOS = "<eos>"
_SPECIAL = (PAD, UNK, BOS, EOS)


class VocabularyTokenizer:
    """Whitespace/punctuation tokenizer with an explicitly fitted vocabulary."""

    def __init__(self, vocabulary: dict[str, int] | None = None):
        self.token_to_id = dict(vocabulary or {token: i for i, token in enumerate(_SPECIAL)})
        self._validate()

    def _validate(self):
        if any(token not in self.token_to_id for token in _SPECIAL):
            raise ValueError("vocabulary must include pad, unk, bos, and eos tokens")
        ids = list(self.token_to_id.values())
        if len(ids) != len(set(ids)) or sorted(ids) != list(range(len(ids))):
            raise ValueError("vocabulary IDs must be unique and contiguous from zero")

    @staticmethod
    def tokenize(text: str) -> list[str]:
        if not isinstance(text, str):
            raise TypeError("instruction must be a string")
        return re.findall(r"[a-z0-9]+|[^\\w\\s]", text.lower())

    def fit(self, texts: Iterable[str], min_frequency: int = 1):
        if min_frequency < 1:
            raise ValueError("min_frequency must be >= 1")
        counts = Counter(token for text in texts for token in self.tokenize(text))
        tokens = sorted(token for token, count in counts.items()
                        if count >= min_frequency and token not in _SPECIAL)
        self.token_to_id = {token: i for i, token in enumerate(_SPECIAL)}
        self.token_to_id.update({token: i + len(_SPECIAL) for i, token in enumerate(tokens)})
        self._validate()
        return self

    def encode(self, text: str, max_length: int | None = None) -> list[int]:
        ids = [self.token_to_id[BOS]]
        ids.extend(self.token_to_id.get(token, self.token_to_id[UNK])
                   for token in self.tokenize(text))
        ids.append(self.token_to_id[EOS])
        if max_length is not None:
            if max_length < 2:
                raise ValueError("max_length must be at least 2")
            ids = ids[:max_length]
            ids[-1] = self.token_to_id[EOS]
        return ids

    def decode(self, ids: Iterable[int]) -> str:
        reverse = {value: key for key, value in self.token_to_id.items()}
        tokens = [reverse.get(int(index), UNK) for index in ids]
        return " ".join(token for token in tokens if token not in _SPECIAL)

    @property
    def vocabulary_size(self) -> int:
        return len(self.token_to_id)
