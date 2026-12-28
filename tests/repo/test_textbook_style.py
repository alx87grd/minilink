"""The library reads as RULES §5 asks: no new offence, and none left on the list once fixed."""

from tests.repo.textbook_style import CHECKS, census, read_allowlist


def test_the_library_keeps_the_textbook_style():
    found, allowed = census(), read_allowlist()
    new = [f"{key} ({CHECKS[key.split(chr(9))[0]]})" for key in found - allowed]

    assert not new
    assert not allowed - found, "python tests/repo/textbook_style.py --write"
