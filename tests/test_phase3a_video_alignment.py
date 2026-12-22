import pytest
from experiments.phase3a.evaluation.visualize import nearest_frames


def test_align_by_stamp_instead_of_playback_duration():
    assert nearest_frames([5,12,25,40], [6,23,36]).tolist() == [0,2,3]
    with pytest.raises(ValueError):
        nearest_frames([5,25,12], [15])


def test_sim_clock_video_pair(tmp_path):
    import shutil
    import cv2
    import numpy as np
    from experiments.phase3a.evaluation.visualize import align_camera
    if not shutil.which("ffmpeg"):
        pytest.skip("Video encoder unavailable")
    for stem, times in (("camera", [1,11,21,31,41]), ("top", [10,30])):
        path = tmp_path / (stem + ".mp4")
        video = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 10., (64,48))
        for t in times:
            video.write(np.full((48,64,3),t*4,np.uint8))
        video.release()
        np.savetxt(path.with_suffix(".timestamps_ns"),np.array(times)*1000000,fmt="%d")
    report = align_camera(tmp_path/"camera.mp4",tmp_path/"top.mp4",tmp_path/"out.mp4",48)
    assert report["frames"] == 2 and report["max_delta_ms"] == 1
