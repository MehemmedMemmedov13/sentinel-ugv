import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


@pytest.fixture(autouse=True)
def _nav_logs_in_tmp(tmp_path, monkeypatch):
    """The nav block records every live session; keep test recordings out of the project."""
    from sentinel_command import settings

    monkeypatch.setattr(settings, "NAV_LOG_DIR", str(tmp_path / "nav_logs"))
