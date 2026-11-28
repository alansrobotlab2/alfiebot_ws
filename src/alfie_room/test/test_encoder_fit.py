"""fit_crop keeps the frame's aspect (no square squash) and only crops a
frame that is already the encoder size within a patch or two."""
import numpy as np

from alfie_room.encoder import fit_crop


def test_camera_frame_is_cropped_not_resampled():
    img = np.arange(256 * 352 * 3, dtype=np.uint32).reshape(256, 352, 3)
    out = fit_crop(img, 350, 252)
    assert out.shape[:2] == (252, 350)
    assert np.array_equal(out, img[2:254, 1:351])


def test_other_sizes_scale_to_cover_then_crop():
    for h, w in ((600, 800), (100, 100), (480, 640)):
        img = np.zeros((h, w, 3), np.uint8)
        assert fit_crop(img, 350, 252).shape[:2] == (252, 350)
