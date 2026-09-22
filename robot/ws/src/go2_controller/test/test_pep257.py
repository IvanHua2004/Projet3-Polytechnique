"""Run the pep257 docstring linter over this package."""

from ament_pep257.main import main
import pytest


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257():
    # D213 and D212 are mutually exclusive rules about where a multi-line
    # docstring summary starts. ament already ignores D212, so ignoring D213
    # too would leave neither enforced; we keep the summary on the first line,
    # which is what D212 describes.
    rc = main(argv=[".", "test", "--add-ignore", "D213"])
    assert rc == 0, "Found code style errors / warnings"
