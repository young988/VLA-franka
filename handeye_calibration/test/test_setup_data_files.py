from pathlib import Path


def test_setup_installs_runtime_calibration_results():
    source = (Path(__file__).parents[1] / "setup.py").read_text(encoding="utf-8")

    assert "calibration_data_files()" in source
    assert "'eye_to_hand'" in source
    assert "'*.csv'" in source
