"""check_authors.py: noreply addresses pass, anything else is reported. Fixtures are built by concatenation."""

import contextlib
import io
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import check_authors as ca  # noqa: E402

AT = "@"
NOREPLY = "123+bot" + AT + "users.noreply.github" + ".com"
PLAIN = "someone" + AT + "example" + ".com"


class CheckAuthorsTest(unittest.TestCase):
    def test_counts_author_and_committer_once_per_commit(self):
        counts = ca.count_addresses([NOREPLY + " " + NOREPLY, PLAIN + " " + NOREPLY])
        self.assertEqual(counts[NOREPLY], 2)
        self.assertEqual(counts[PLAIN], 1)

    def test_only_noreply_addresses_pass(self):
        self.assertEqual(ca.bad_addresses({NOREPLY: 3}), [])
        self.assertEqual(ca.bad_addresses({NOREPLY: 3, PLAIN: 1}), [PLAIN])

    def test_a_non_noreply_address_is_printed_masked(self):
        addr = "someone" + "@" + "example.org"
        self.assertEqual(ca.masked(addr), "***@example.org")
        self.assertNotIn("someone", ca.masked(addr))

    def test_report_mode_passes_and_gate_mode_fails_on_this_history(self):
        counts = ca.commit_addresses(ca.REPO)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(ca.main(["--report"]), 0)
            self.assertEqual(ca.main([]), 1 if ca.bad_addresses(counts) else 0)


if __name__ == "__main__":
    unittest.main()
