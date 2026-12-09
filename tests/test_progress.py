from io import StringIO

from usv.runtime.progress import ProgressReporter


def test_progress_reporter_shows_stages_percent_and_completion():
    output = StringIO()
    progress = ProgressReporter(stream=output, interval_s=0)

    progress.stage("Membuka sumber")
    progress.update("Frame", 5, 10, "state=S1_GATES", force=True)
    progress.finish("Selesai")

    rendered = output.getvalue()
    assert "[progress] Membuka sumber" in rendered
    assert "[progress] Frame: 5/10 (50%) | state=S1_GATES" in rendered
    assert "[progress] Selesai" in rendered


def test_progress_reporter_handles_unknown_totals():
    output = StringIO()
    progress = ProgressReporter(stream=output, interval_s=0)

    progress.update("Perekaman", 12, detail="120 frame", force=True)

    assert "Perekaman: 12 completed | 120 frame" in output.getvalue()
