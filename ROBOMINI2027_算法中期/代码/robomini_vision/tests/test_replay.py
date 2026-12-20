from tools.replay_regression import match, replay
import pytest


@pytest.fixture(scope='module')
def records():
    return list(replay())


def test_frozen_blue_frames(records):
    originals = [r for r in records if r['variant']=='original']
    assert len(originals)==15
    assert all(r['matched'] for r in originals)


def test_illumination_noise_and_blur(records):
    # Separate robustness experiments from exact replay. These floors record
    # the observed baseline, not an assertion that every noisy image is correct.
    for variant, minimum in [('brightness_65pct',14),('noise_sigma_6',15),('gaussian_sigma_1',13)]:
        rows = [r for r in records if r['variant']==variant]
        assert len(rows)==15
        assert sum(r['matched'] for r in rows) >= minimum


def test_dont_reuse_a_detection():
    assert not match([['active',1,1],['active',2,1]],[['active',1,1]])


def test_state_change_and_extra_detection():
    assert not match([['pending',1,1]],[['active',1,1]])
    assert not match([],[['active',1,1]])


def test_match_tolerance():
    assert match([['active',2,0]],[['active',0,0]])
    assert not match([['active',2.1,0]],[['active',0,0]])
