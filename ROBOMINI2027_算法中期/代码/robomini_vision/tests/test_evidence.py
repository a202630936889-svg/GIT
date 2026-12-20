from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
import pytest
from robomini_vision.evidence import complete, describe, summarize


@pytest.mark.parametrize("counts,expected", [
    ([],False), ([5]*3,False), ([5,5,5,4],False), ([5]*4,True)])
def test_final_overlay(counts, expected):
    assert complete(counts) == expected


def test_no_samples():
    assert describe([]) is None
    assert describe([float('nan')]) is None


def test_pose_stages():
    report = summarize([dict(kind='pose', mode=m, pnp_error_m=x)
                        for m,x in [('small',.01),('big',.03)]], [], [3,5])
    assert report['pnp_error_m_by_stage']['small']['median'] == .01
    assert report['processing_ms']['median'] == 4


def test_miss_timing_does_not_change_counts():
    rows = [dict(kind='classification', expected='pending', predicted='missed',stamp=t)
            for t in [.8,.85,.95,1.01]]
    report = summarize(rows,[dict(stamp=1., valid=True)],[])
    assert report['misses_within_150ms_before_hit'] == 2
    assert report['confusion'][0]['count'] == 4


def test_invalid_hit_excluded():
    rows = [dict(kind='classification',expected='pending',predicted='missed',stamp=.93)]
    assert summarize(rows,[dict(stamp=1.,valid=False)],[])['misses_with_hit_reference']==0


def test_recording_waits_for_rendered_score(tmp_path):
    pytest.importorskip('rclpy')
    from robomini_vision.assessment import Assessment
    node = SimpleNamespace(latest_frame=None, writer=Mock(), output=tmp_path,
                           score={'mode_hits':[5]*4},frame_counts=[5,5,5,4],
                           frame_index=[], image_stamp=1., image_mode="big", first_final_frame=None, frames_written=0)
    Assessment.video_tick(node)
    node.writer.write.assert_not_called()
    node.latest_frame = np.zeros((64,128,3),np.uint8)
    Assessment.video_tick(node)
    assert node.first_final_frame is None
    assert not (tmp_path/'final.png').exists()
    node.frame_counts = [5]*4
    Assessment.video_tick(node)
    Assessment.video_tick(node)
    assert node.first_final_frame == 1
    assert node.frames_written == 3
    assert (tmp_path/'final.png').exists()


@pytest.mark.parametrize('statuses', [{1.01:{'target':True}}, {1.0:{'target':None}}])
def test_no_stale_pose(statuses):
    from robomini_vision.evidence import pose_sample
    assert pose_sample({'stamp':1.0}, statuses) is None
