"""This repository is public: no file in it names a vehicle maker's product, or a
private project that uses the images. A hull is known by a generic id, auv-100 and so
on; the client on SERIAL0 is the companion computer. The words are built from halves
here so this file does not trip itself."""

import subprocess
from pathlib import Path

import pytest

WORDS = ("re" + "mus", "pro" + "teus")
ROOT = Path(__file__).resolve().parents[2]


def _tracked() -> list[Path]:
    try:
        out = subprocess.run(
            ["git", "ls-files", "-z"],
            cwd=ROOT,
            capture_output=True,
            check=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("not a git checkout")
    return [ROOT / n for n in out.decode().split("\0") if n]


def _says_a_word(text: str) -> bool:
    low = text.lower()
    return any(w in low for w in WORDS)


def _found() -> list[str]:
    found = []
    for path in _tracked():
        if not path.is_file():
            continue
        try:
            text = path.read_text(errors="ignore")
        except OSError:
            continue
        for n, line in enumerate(text.splitlines(), 1):
            if _says_a_word(line):
                found.append(f"{path.relative_to(ROOT)}:{n}")
        if _says_a_word(path.name):
            found.append(str(path.relative_to(ROOT)))
    return found


def test_no_tracked_file_says_the_words():
    found = _found()
    assert not found, "these words are not used here: " + ", ".join(found)


@pytest.mark.parametrize("word", WORDS)
def test_the_check_catches_each_word(tmp_path, monkeypatch, word):
    """The scan itself works: a file, or a file name, that has a word is found."""
    (tmp_path / "a.txt").write_text(f"fine\nthe {word.upper()} 100\n")
    (tmp_path / f"{word}.txt").write_text("fine\n")
    subprocess.run(["git", "init", "-q"], cwd=tmp_path, check=True)
    subprocess.run(["git", "add", "."], cwd=tmp_path, check=True)
    monkeypatch.setitem(globals(), "ROOT", tmp_path)
    assert sorted(_found()) == sorted(["a.txt:2", f"{word}.txt"])
