import unittest

from vla_tokenizer import VocabularyTokenizer, BOS, EOS, UNK


class TestVocabularyTokenizer(unittest.TestCase):
    def test_fit_encode_decode(self):
        tokenizer = VocabularyTokenizer().fit(["Move TCP to target.", "Move slowly."])
        encoded = tokenizer.encode("Move TCP to target.")
        self.assertEqual(encoded[0], tokenizer.token_to_id[BOS])
        self.assertEqual(encoded[-1], tokenizer.token_to_id[EOS])
        self.assertEqual(tokenizer.decode(encoded), "move tcp to target .")

    def test_unknown_and_truncation(self):
        tokenizer = VocabularyTokenizer().fit(["move to target"])
        self.assertIn(tokenizer.token_to_id[UNK], tokenizer.encode("move unknown"))
        result = tokenizer.encode("move to target", max_length=3)
        self.assertEqual(len(result), 3)
        self.assertEqual(result[-1], tokenizer.token_to_id[EOS])

    def test_invalid_max_length(self):
        with self.assertRaises(ValueError):
            VocabularyTokenizer().encode("move", max_length=1)


if __name__ == "__main__":
    unittest.main()
