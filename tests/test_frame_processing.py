import numpy as np
import pytest

from usv.hardware.devices import (
    VideoFileFrames, effective_sample_rate, frame_content_rect, resize_frame,
    sampled_frame_index,
)


def test_resize_frame_returns_configured_square_dimensions():
    source = np.zeros((1080, 1844, 3), dtype=np.uint8)

    result = resize_frame(source, 511, 511)

    assert result.shape == (511, 511, 3)
    assert tuple(result[0, 0]) == (114, 114, 114)
    assert tuple(result[255, 255]) == (0, 0, 0)


def test_resize_frame_preserves_object_aspect_ratio():
    source = np.zeros((200, 400, 3), dtype=np.uint8)
    source[50:150, 100:300] = (0, 0, 255)

    result = resize_frame(source, 100, 100)

    red = np.where(result[:, :, 2] == 255)
    ratio = (red[1].max() - red[1].min() + 1) / (red[0].max() - red[0].min() + 1)
    assert 1.9 <= ratio <= 2.1
    assert tuple(result[0, 0]) == (114, 114, 114)


def test_resize_frame_preserves_already_matching_frame():
    source = np.zeros((511, 511, 3), dtype=np.uint8)

    assert resize_frame(source, 511, 511) is source


def test_frame_content_rect_reports_centered_letterbox_bounds():
    assert frame_content_rect((1080, 1844, 3), 511, 511) == (0, 106, 511, 299)
    assert frame_content_rect((511, 511, 3), 511, 511) == (0, 0, 511, 511)


def test_video_replay_advances_to_next_frame_without_pause():
    class Capture:
        def __init__(self):
            self.frames = [np.full((2, 2, 3), value, dtype=np.uint8)
                           for value in (10, 20)]
            self.reads = 0

        def get(self, _property):
            return 1000.0

        def set(self, _property, value):
            assert value == 0
            self.reads = 0
            return True

        def read(self):
            frame = self.frames[self.reads]
            self.reads += 1
            return True, frame.copy()

        def release(self):
            pass

    capture = Capture()
    stream = VideoFileFrames(capture, fallback_fps=30)
    ok, first, _ = stream.read(0.1)
    ok_next, next_frame, _ = stream.read(0.1)
    assert ok and ok_next
    assert capture.reads == 2
    assert np.all(first == 10)
    assert np.all(next_frame == 20)


def test_video_replay_restart_rewinds_source_and_media_clock(monkeypatch):
    class FakeClock:
        now = 5.0

        def monotonic(self):
            return self.now

    class Capture:
        def __init__(self):
            self.position = 2

        def get(self, _property):
            return 30.0

        def set(self, _property, value):
            self.position = value
            return True

        def read(self):
            frame = np.full((1, 1, 3), self.position, dtype=np.uint8)
            self.position += 1
            return True, frame

        def release(self):
            pass

    clock = FakeClock()
    monkeypatch.setattr("usv.hardware.devices.time", clock)
    capture = Capture()
    stream = VideoFileFrames(capture, fallback_fps=30)
    stream.next_frame_at = 1.0

    stream.restart()
    ok, frame, frame_time = stream.read(0.1)

    assert ok
    assert capture.position == 1
    assert int(frame[0, 0, 0]) == 0
    assert frame_time == clock.now


def test_video_replay_restart_reports_failed_rewind():
    class Capture:
        def get(self, _property):
            return 30.0

        def set(self, _property, _value):
            return False

    stream = VideoFileFrames(Capture(), fallback_fps=30)
    with pytest.raises(RuntimeError, match="Unable to rewind"):
        stream.restart()


def test_video_replay_timestamps_frame_when_it_is_delivered(monkeypatch):
    class FakeClock:
        now = 2.0

        def monotonic(self):
            return self.now

        def sleep(self, duration):
            self.now += duration

    class Capture:
        def get(self, _property):
            return 30.0

        def read(self):
            clock.now += 0.4
            return True, np.zeros((1, 1, 3), dtype=np.uint8)

    clock = FakeClock()
    monkeypatch.setattr("usv.hardware.devices.time", clock)
    stream = VideoFileFrames(Capture(), fallback_fps=30)

    ok, _frame, frame_time = stream.read(0.1)

    assert ok
    assert frame_time == clock.now


def test_video_replay_drops_late_frames_to_keep_media_clock(monkeypatch):
    """Slow processing should skip overdue frames instead of stretching playback."""
    class FakeClock:
        now = 0.0

        def monotonic(self):
            return self.now

        def sleep(self, duration):
            self.now += duration

    class Capture:
        def __init__(self):
            self.index = 0
            self.grabbed = 0

        def get(self, _property):
            return 30.0

        def grab(self):
            if self.index >= 6:
                return False
            self.index += 1
            self.grabbed += 1
            return True

        def read(self):
            if self.index >= 6:
                return False, None
            frame = np.full((1, 1, 3), self.index, dtype=np.uint8)
            self.index += 1
            return True, frame

        def release(self):
            pass

    clock = FakeClock()
    monkeypatch.setattr("usv.hardware.devices.time", clock)
    capture = Capture()
    stream = VideoFileFrames(capture, fallback_fps=30)

    ok, first, first_time = stream.read(0.1)
    clock.now += 0.1
    ok_next, next_frame, next_time = stream.read(0.1)

    assert ok and ok_next
    assert int(first[0, 0, 0]) == 0
    assert int(next_frame[0, 0, 0]) == 3
    assert capture.grabbed == 2
    assert abs(next_time - 0.1) < 1e-9
    assert abs(clock.now - 0.1) < 1e-9


def test_sitl_video_sampling_uses_fixed_frame_indices_when_processing_is_slow(monkeypatch):
    class FakeClock:
        now = 0.0

        def monotonic(self):
            return self.now

        def sleep(self, duration):
            self.now += duration

    class Capture:
        def __init__(self):
            self.index = 0
            self.grabbed = 0

        def get(self, _property):
            return 30.0

        def set(self, _property, value):
            self.index = int(value)
            return True

        def grab(self):
            self.index += 1
            self.grabbed += 1
            return True

        def read(self):
            frame = np.full((1, 1, 3), self.index, dtype=np.uint8)
            self.index += 1
            return True, frame

        def release(self):
            pass

    clock = FakeClock()
    monkeypatch.setattr("usv.hardware.devices.time", clock)
    capture = Capture()
    stream = VideoFileFrames(capture, fallback_fps=30, sample_rate_hz=10)

    ok, first, _ = stream.read(0.1)
    clock.now += 0.4
    ok_next, second, _ = stream.read(0.1)

    assert ok and ok_next
    assert int(first[0, 0, 0]) == 0
    assert int(second[0, 0, 0]) == 3
    assert capture.grabbed == 2
    assert stream.media_time_s == pytest.approx(3 / 30)


def test_fixed_rate_sampling_selects_same_indices_for_all_runtimes():
    assert effective_sample_rate(source_fps=5, requested_rate_hz=10) == 5
    assert effective_sample_rate(source_fps=29.97, requested_rate_hz=10) == 10
    assert [
        sampled_frame_index(sample, source_fps=29.97, sample_rate_hz=10)
        for sample in range(5)
    ] == [0, 3, 6, 9, 12]


def test_sitl_video_at_source_rate_delivers_every_frame_even_when_late(monkeypatch):
    class FakeClock:
        now = 0.0

        def monotonic(self):
            return self.now

        def sleep(self, duration):
            self.now += duration

    class Capture:
        def __init__(self):
            self.index = 0
            self.grabbed = 0

        def get(self, _property):
            return 30.0

        def grab(self):
            self.index += 1
            self.grabbed += 1
            return True

        def read(self):
            frame = np.full((1, 1, 3), self.index, dtype=np.uint8)
            self.index += 1
            return True, frame

        def release(self):
            pass

    clock = FakeClock()
    monkeypatch.setattr("usv.hardware.devices.time", clock)
    capture = Capture()
    stream = VideoFileFrames(capture, fallback_fps=30, sample_rate_hz=30)

    ok_first, first, _ = stream.read(0.1)
    clock.now += 0.1
    ok_second, second, _ = stream.read(0.1)

    assert ok_first and ok_second
    assert [int(first[0, 0, 0]), int(second[0, 0, 0])] == [0, 1]
    assert capture.grabbed == 0
    assert stream.media_time_s == pytest.approx(1 / 30)


@pytest.mark.parametrize(("width", "height"), [(0, 511), (511, 0), (-1, 511)])
def test_resize_frame_rejects_nonpositive_dimensions(width, height):
    with pytest.raises(ValueError, match="must be positive"):
        resize_frame(np.zeros((10, 10, 3), dtype=np.uint8), width, height)
