"""Shared helpers for the qbdata tests: a throwaway copy of the repo's data/ folder."""

import os
import shutil
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import common  # noqa: E402


class DataCopy:
    """A temporary repo folder holding a copy of data/*.json. Use as a context manager."""

    def __enter__(self):
        self.root = tempfile.mkdtemp(prefix="qbdata-test-")
        shutil.copytree(common.DATA, os.path.join(self.root, "data"))
        return self

    def __exit__(self, *exc):
        shutil.rmtree(self.root, ignore_errors=True)

    def path(self, name):
        return os.path.join(self.root, "data", name)

    def load(self, name):
        return common.load_json(self.path(name))

    def save(self, name, doc):
        common.write_text(self.path(name), common.dumps(doc))
