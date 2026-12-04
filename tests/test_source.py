import logging
import socket
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import closing, contextmanager, suppress

import pytest
from mock_naoqi import PEPPER_KEYS, MockNaoqi, Target
from rates import assert_rate_settles

from naoqi_viewer.model import JOINT_NAMES, PEPPER_JOINT_NAMES
from naoqi_viewer.source import (
    NaoqiSource,
    Sample,
    TargetInfo,
    connect,
    normalize_url,
    wait_for_target,
)

RED_V5 = {  # as read on a red NAO V5 under NAOqi 2.1.4.13
    "RobotConfig/Body/Type": "Nao",
    "RobotConfig/Body/Version": "5.0.0",
    "RobotConfig/Body/Color": "RedP185C",
    "RobotConfig/Head/Color": "RedP185C",
}

TILTED_TORSO = (1, 0, 0, 0.2, 0, 1, 0, -0.1, 0, 0, 1, 0.3, 0, 0, 0, 1)


def wait_until(condition: Callable[[], bool], timeout: float = 5.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        time.sleep(0.01)


def latest(src: NaoqiSource) -> Sample:
    sample = src.latest()
    assert sample is not None
    return sample


def first_sample(src: NaoqiSource) -> Sample:
    wait_until(lambda: src.latest() is not None)
    return latest(src)


def free_url() -> str:
    """A loopback URL nothing listens on (a mock's port, released)."""
    mock = MockNaoqi().start()
    mock.close()
    return mock.url


def test_samples_carry_the_measured_pose(mock_naoqi: tuple[str, MockNaoqi]):
    url, mock = mock_naoqi
    mock.set_pose({"HeadYaw": 0.5, "LKneePitch": 1.2}, torso_transform=TILTED_TORSO)
    with closing(NaoqiSource(url)) as src:
        sample = first_sample(src)
        assert sample.seq >= 1
        assert sample.pose.angles["HeadYaw"] == pytest.approx(0.5)
        assert sample.pose.angles["LKneePitch"] == pytest.approx(1.2)
        assert set(sample.pose.angles) == set(JOINT_NAMES)
        assert sample.pose.torso_pos == pytest.approx((0.2, -0.1, 0.3))
        assert sample.commanded is None

        mock.set_pose({"HeadYaw": -0.4})
        wait_until(lambda: latest(src).pose.angles["HeadYaw"] == pytest.approx(-0.4))
        assert latest(src).seq > sample.seq


# Rates any machine reaches, a slow CI runner included (one polled 27 Hz at most): the test
# is that polling follows rate_hz, not how fast a machine can poll.
@pytest.mark.parametrize(("rate_hz", "low", "high"), [(5, 4, 6), (15, 13, 16)])
def test_rate_follows_rate_hz(
    mock_naoqi: tuple[str, MockNaoqi], rate_hz: float, low: float, high: float
):
    url, _ = mock_naoqi
    with closing(NaoqiSource(url, rate_hz=rate_hz)) as src:
        first_sample(src)
        assert_rate_settles(src.rate, low, high)


def test_commanded_angles_when_requested(mock_naoqi: tuple[str, MockNaoqi]):
    url, mock = mock_naoqi
    mock.set_pose(
        {"RShoulderPitch": 0.3},
        torso_transform=TILTED_TORSO,
        commanded={"RShoulderPitch": 0.9},
    )
    with closing(NaoqiSource(url, commanded=True)) as src:
        sample = first_sample(src)
        assert sample.pose.angles["RShoulderPitch"] == pytest.approx(0.3)
        assert sample.commanded is not None
        assert sample.commanded.angles["RShoulderPitch"] == pytest.approx(0.9)
        assert sample.commanded.torso_pos == sample.pose.torso_pos


def test_every_body_name_reaches_the_samples():
    # Which names a model knows is PoseWriter's business: one source serves either robot.
    mock = MockNaoqi(body_names=(*JOINT_NAMES, "LFoo")).start()
    try:
        mock.set_pose({"LFoo": 0.4})
        with closing(NaoqiSource(mock.url)) as src:
            first_sample(src)
            assert latest(src).pose.angles["LFoo"] == pytest.approx(0.4)
    finally:
        mock.close()


def test_a_peppers_body_reaches_the_samples():
    mock = MockNaoqi(body="pepper", robot=PEPPER_KEYS).start()
    try:
        mock.set_pose({"KneePitch": 0.2, "WheelFL": 1.5})
        with closing(NaoqiSource(mock.url)) as src:
            first_sample(src)
            angles = latest(src).pose.angles
            assert set(angles) == set(PEPPER_JOINT_NAMES)
            assert angles["KneePitch"] == pytest.approx(0.2)
            assert angles["WheelFL"] == pytest.approx(1.5)
            assert src.info is not None and src.info.robot_kind == "pepper"
    finally:
        mock.close()


@pytest.mark.parametrize(
    ("target", "version", "expected_version"),
    [
        ("virtual", "2.1.4.13", None),
        ("naoqi-sim", "2.8.7.4", "2.8.7.4"),
        ("real", "2.8.6.23", "2.8.6.23"),
    ],
)
def test_target_identification(
    target: Target, version: str, expected_version: str | None
):
    mock = MockNaoqi(target=target, version=version).start()
    try:
        with closing(NaoqiSource(mock.url)) as src:
            wait_until(lambda: src.info is not None)
            assert src.info is not None
            assert (src.info.target, src.info.naoqi_version, src.info.url) == (
                target,
                expected_version,
                mock.url,
            )
    finally:
        mock.close()


@pytest.mark.parametrize(
    ("target", "robot", "expected"),
    [
        ("real", RED_V5, ("Nao", "5.0.0", "RedP185C", "NAO V5")),
        (
            "naoqi-sim",
            {"RobotConfig/Body/Type": "Nao", "RobotConfig/Body/Version": "6.0.0"},
            ("Nao", "6.0.0", None, "NAO V6"),
        ),
        # A desktop naoqi-bin publishes none of the keys.
        ("virtual", {}, (None, None, None, None)),
        # The head's colour when the body names none; values stripped, empty ones dropped.
        (
            "naoqi-sim",
            {
                "RobotConfig/Body/Type": "",
                "RobotConfig/Body/Version": " 4.0.0 ",
                "RobotConfig/Head/Color": "Orange021C",
            },
            (None, "4.0.0", "Orange021C", "V4"),
        ),
        # The body's colour first.
        (
            "real",
            {
                "RobotConfig/Body/Color": "BlueP326C",
                "RobotConfig/Head/Color": "RedP185C",
            },
            (None, None, "BlueP326C", None),
        ),
        # A Pepper: its body is Juliette, its colour keys hold 0, which names none.
        ("naoqi-sim", PEPPER_KEYS, ("Juliette", "1.1.0", None, "Pepper (body 1.1.0)")),
    ],
)
def test_robot_identification(
    target: Target,
    robot: dict[str, str],
    expected: tuple[str | None, str | None, str | None, str | None],
):
    mock = MockNaoqi(target=target, robot=robot).start()
    try:
        with closing(NaoqiSource(mock.url)) as src:
            wait_until(lambda: src.info is not None)
            info = src.info
            assert info is not None
            assert (
                info.robot_type,
                info.robot_version,
                info.robot_color,
                info.robot,
            ) == expected
    finally:
        mock.close()


@pytest.mark.parametrize(
    ("robot_type", "robot_version", "label"),
    [
        ("Nao", "5.0.0", "NAO V5"),
        ("Nao", "3.3.0", "NAO V3.3"),
        ("Juliette", "1.1.0", "Pepper (body 1.1.0)"),  # a Pepper's body version, as is
        ("Pepper", "1.8", "Pepper (body 1.8)"),
        ("Juliette", None, "Pepper"),
        ("Romeo", "1.0.0", "Romeo V1"),
        ("Nao", "6.0.0-rc", "NAO 6.0.0-rc"),
        ("Nao", "6", "NAO 6"),
        (None, None, None),
    ],
)
def test_robot_label(
    robot_type: str | None, robot_version: str | None, label: str | None
):
    info = TargetInfo(
        "tcp://nao.local:9559", "real", "2.1.4.13", robot_type, robot_version
    )
    assert info.robot == label


def test_nothing_before_the_first_connection():
    with closing(NaoqiSource(free_url())) as src:
        time.sleep(0.3)
        assert src.latest() is None
        assert src.info is None
        assert src.rate() == 0.0


def test_failing_calls_keep_the_last_sample_then_recover(
    mock_naoqi: tuple[str, MockNaoqi],
):
    url, mock = mock_naoqi
    mock.set_pose({"HeadPitch": 0.2})
    with closing(NaoqiSource(url)) as src:
        first_sample(src)
        mock.fail_calls("ALMotion is gone")
        time.sleep(0.1)
        stalled = src.latest()
        assert stalled is not None
        time.sleep(0.3)
        assert src.latest() is stalled
        assert time.monotonic() - stalled.received_at >= 0.3
        assert src.rate() < 50

        mock.fail_calls(None)
        mock.set_pose({"HeadPitch": -0.1})
        wait_until(lambda: latest(src).seq > stalled.seq)
        assert latest(src).pose.angles["HeadPitch"] == pytest.approx(-0.1)


def test_reconnects_after_naoqi_restarts_and_reidentifies(
    mock_naoqi: tuple[str, MockNaoqi],
):
    url, mock = mock_naoqi
    with closing(NaoqiSource(url)) as src:
        before = first_sample(src)
        assert src.info is not None and src.info.target == "virtual"
        mock.disconnect()
        time.sleep(0.2)
        assert latest(src).seq - before.seq < 15

        mock.target = "naoqi-sim"
        mock.version = "0.4.0"
        mock.robot = RED_V5
        mock.restart()
        mock.set_pose({"LElbowRoll": -1.0})
        wait_until(
            lambda: latest(src).pose.angles["LElbowRoll"] == pytest.approx(-1.0),
            timeout=10,
        )
        assert src.info is not None and (
            src.info.target,
            src.info.naoqi_version,
            src.info.robot,
        ) == ("naoqi-sim", "0.4.0", "NAO V5")


def test_connects_once_naoqi_appears():
    mock = MockNaoqi()
    mock.url = free_url()
    with closing(NaoqiSource(mock.url)) as src:
        time.sleep(0.3)
        assert src.latest() is None
        mock.start()
        try:
            wait_until(lambda: src.latest() is not None, timeout=10)
            assert src.info is not None and src.info.url == mock.url
        finally:
            mock.close()


def test_the_source_never_changes_robot_state(mock_naoqi: tuple[str, MockNaoqi]):
    url, mock = mock_naoqi
    with closing(NaoqiSource(url, commanded=True)) as src:
        wait_until(lambda: src.latest() is not None and latest(src).seq >= 5)
    assert mock.calls_to("getAngles")
    assert not mock.calls_to("setStiffnesses")
    assert not mock.calls_to("angleInterpolation")
    assert not mock.calls_to("insertData")


def test_close_is_prompt_while_waiting_to_reconnect():
    src = NaoqiSource(free_url())
    time.sleep(0.5)
    started = time.monotonic()
    src.close()
    assert time.monotonic() - started < 0.5


@contextmanager
def silent_url() -> Iterator[str]:
    """A port that accepts TCP but never speaks qi: a connect attempt to it stays pending, as
    one to a refused port does for 2 s on Windows, or to an unreachable host anywhere."""
    with socket.create_server(("127.0.0.1", 0)) as server:
        yield f"tcp://127.0.0.1:{server.getsockname()[1]}"


def finishes_within(seconds: float, call: Callable[[], object]) -> bool:
    """Run `call` on a daemon thread; whether it returned (or raised) within `seconds`. A call
    that blocks for good fails the test instead of hanging the run."""

    def run() -> None:
        with suppress(Exception):  # only the time it takes matters here
            call()

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    thread.join(seconds)
    return not thread.is_alive()


def test_cancel_gives_up_an_attempt_in_flight():
    cancel = threading.Event()
    errors: list[Exception] = []

    def attempt() -> None:
        try:
            connect(url, cancel=cancel)
        except ConnectionError as exc:
            errors.append(exc)

    with silent_url() as url:
        threading.Timer(0.3, cancel.set).start()
        assert finishes_within(0.8, attempt)
    assert len(errors) == 1 and "cancelled" in str(errors[0])


def test_close_is_prompt_while_an_attempt_is_in_flight():
    with silent_url() as url:
        src = NaoqiSource(url)
        time.sleep(0.3)
        assert finishes_within(0.5, src.close)


def test_normalize_url():
    assert normalize_url("nao.local") == "tcp://nao.local:9559"
    assert normalize_url("192.168.1.12:9560") == "tcp://192.168.1.12:9560"
    assert normalize_url("tcp://127.0.0.1:9559") == "tcp://127.0.0.1:9559"


def test_connect_accepts_a_url_without_scheme(mock_naoqi: tuple[str, MockNaoqi]):
    url, _ = mock_naoqi
    session = connect(url.removeprefix("tcp://"))
    try:
        assert session.service("ALMotion").getBodyNames("Body") == list(JOINT_NAMES)
    finally:
        session.close()


def test_a_failed_connect_is_not_retried():
    # A server that hangs up at once, as NAOqi seemed to for libqi 3.1.6 (an instant
    # `disconnected`): one attempt, then ConnectionError naming the URL.
    accepted: list[socket.socket] = []
    with socket.create_server(("127.0.0.1", 0)) as server:
        server.settimeout(0.1)

        def hang_up() -> None:
            while server.fileno() != -1:
                try:
                    peer, _ = server.accept()
                except TimeoutError:
                    continue
                except OSError:  # the server closed
                    return
                accepted.append(peer)
                peer.close()

        threading.Thread(target=hang_up, daemon=True).start()
        url = f"tcp://127.0.0.1:{server.getsockname()[1]}"
        with pytest.raises(ConnectionError, match=url):
            connect(url)
        time.sleep(1.0)  # room for a retry (the old one came after 0.2 s)
    assert len(accepted) == 1


def test_connect_stops_when_cancelled():
    cancel = threading.Event()
    cancel.set()
    started = time.monotonic()
    with pytest.raises(ConnectionError, match="cancelled"):
        connect(free_url(), cancel=cancel)
    assert time.monotonic() - started < 0.5


# --- wait_for_target ------------------------------------------------------------------


def test_wait_for_target_returns_once_naoqi_answers(caplog: pytest.LogCaptureFixture):
    mock = MockNaoqi(target="naoqi-sim", robot=PEPPER_KEYS, body="pepper")
    mock.url = free_url()
    infos: list[TargetInfo] = []
    with caplog.at_level(logging.INFO, logger="naoqi_viewer.source"):
        waiting = threading.Thread(
            target=lambda: infos.append(wait_for_target(mock.url))
        )
        waiting.start()
        # Until it has said it waits: one failed attempt is instant here, 2 s on Windows.
        deadline = time.monotonic() + 10
        while not any("waiting for it" in r.getMessage() for r in caplog.records):
            assert time.monotonic() < deadline, "the wait was never said"
            time.sleep(0.05)
        assert not infos
        mock.start()
        try:
            waiting.join(timeout=10)
        finally:
            mock.close()
    assert infos and infos[0].robot_kind == "pepper"
    assert infos[0].target == "naoqi-sim"
    # Said as it waits: a warning first, then INFO lines.
    waits = [r for r in caplog.records if "NAOqi at" in r.getMessage()]
    assert waits[0].levelno == logging.WARNING
    assert (
        "no NAOqi at" in waits[0].getMessage()
        and "waiting for it" in waits[0].getMessage()
    )
    assert all(r.levelno == logging.INFO for r in waits[1:])


def test_wait_for_target_gives_up_past_its_timeout():
    url = free_url()
    started = time.monotonic()
    with pytest.raises(TimeoutError, match=f"no NAOqi at {url} within 1 s"):
        wait_for_target(url, timeout=1.0)
    assert time.monotonic() - started < 3


def test_wait_for_target_stops_when_cancelled():
    cancel = threading.Event()
    errors: list[Exception] = []

    def wait() -> None:
        try:
            wait_for_target(free_url(), cancel=cancel)
        except ConnectionError as exc:
            errors.append(exc)

    thread = threading.Thread(target=wait, daemon=True)
    thread.start()
    time.sleep(0.3)
    cancel.set()
    thread.join(timeout=2)
    assert not thread.is_alive() and errors
