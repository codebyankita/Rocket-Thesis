"""Chapter 20: the C++ guidance core matches the Python reference."""
import shutil
import subprocess

import numpy as np
import pytest

from thesis.ch20.figures.make_ch20 import build, vectors


@pytest.mark.skipif(shutil.which("g++") is None, reason="needs g++")
def test_cpp_matches_python():
    exe = build()
    txt, ref = vectors(n=30, seed=1)
    out = subprocess.run([str(exe)], input=txt, capture_output=True, text=True, check=True).stdout
    rows = [np.array(l.split()[1:], float) for l in out.strip().splitlines()]
    assert len(rows) == len(ref)
    for r, q in zip(rows, ref):
        assert np.max(np.abs(r - q) / (np.abs(q) + 1.0)) < 1e-9
