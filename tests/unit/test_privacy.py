"""The sim-live token file, the stdout redaction and the private-data check."""

import os
import stat

import pytest
from check_private import scan_text
from fuelsight_sim import live
from redact_token import TokenSource, redact


@pytest.fixture
def state_home(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    return tmp_path


def mode(path):
    return stat.S_IMODE(os.stat(path).st_mode)


def test_token_is_private_and_new_on_every_start(state_home):
    path = live.token_path()
    path.parent.mkdir(parents=True)
    path.write_text("old-token\n")
    os.chmod(path.parent, 0o755)
    os.chmod(path, 0o644)  # a token file left world-readable by something else
    first, second = live.create_token(), live.create_token()
    assert first != second and len(second) >= 32
    assert live.read_token() == second
    assert mode(path) == 0o600 and mode(path.parent) == 0o700


def test_missing_token_says_how_to_start(state_home):
    with pytest.raises(FileNotFoundError, match="isaac-stream"):
        live.read_token()


def test_redaction_follows_the_token_file(state_home):
    source = TokenSource(live.token_path())
    assert redact("before start\n", source.current()) == "before start\n"
    first = live.create_token()
    assert redact(f"token: {first}\n", source.current()) == "token: ***\n"
    second = live.create_token()
    assert redact(f"{second} {first}\n", source.current()) == "*** ***\n"  # old tokens stay masked


def findings(text):
    return [rule for _line, _column, rule in scan_text(text, words=["labhost"])]


@pytest.mark.parametrize("text, rule", [
    ("GITHUB_TOKEN=" + "ghp_" + "a" * 36, "secret"),
    ('auth_token = "' + "k" * 24 + '"', "secret"),
    ("-----BEGIN RSA " + "PRIVATE KEY-----", "secret"),
    ("ssh 10.1.2." + "3", "ip"),
    ("cd /home/" + "someone/ws", "home-path"),
    ("mail jane" + "@uni.edu", "email"),
    ("running on LabHost now", "private-word"),
])
def test_private_data_is_found(text, rule):
    assert rule in findings(text)


@pytest.mark.parametrize("text", [
    "token = read_token()",
    'isaacsim = { version = "==6.2.0.0" }',
    "hostname:=192.168.0.1 on 127.0.0.1",
    "1234+someone@users.noreply.github.com",
    "Co-Authored-By: Claude <noreply@anthropic.com>",
    "cd /home/<user>/ws",
    "a documented range 100.64.0.0/10  private-ok",
    "labhosting is a different word",
])
def test_public_text_passes(text):
    assert findings(text) == []


def test_repository_is_clean():
    """The same check CI runs, from pytest: nothing private is tracked."""
    import check_private

    assert check_private.main([]) == 0
