"""What Alfie says during a calibration, against boards at known poses."""
import os
import re
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import synthetic_board as sb  # noqa: E402

from alfie_depth import calib_core as cc  # noqa: E402
from alfie_depth.calib_guide import board_px, cm, greeting, Guide, lean  # noqa: E402

# Coverage reads distances through the real eyes' field of view (107 degrees
# across); the synthetic lens is narrower, so a board at z reads READS * z here.
READS = 0.677


def board(x=0.0, y=0.0, z=0.5, face=None, deg=0.0):
    """Corner points (left, right) of a board centred at (x, y, z) metres in
    the left eye (x right, y down), turned ``deg`` to face a side."""
    axis = {None: (0, 0, 0), 'left': (0, 1, 0), 'right': (0, -1, 0),
            'up': (-1, 0, 0), 'down': (1, 0, 0)}[face]
    rot = cv2.Rodrigues(np.radians(deg) * np.array(axis, float))[0]
    trans = np.array([x, y, z]) - rot @ np.array([3.5 * sb.PITCH, 2 * sb.PITCH, 0])
    return sb.true_points(rot, trans, 0), sb.true_points(rot, trans, 1)


def guide(min_views=10, **done):
    """A Guide whose coverage already has the phases named in ``done``."""
    cov = cc.Coverage(sb.SIZE, sb.PITCH, sb.PITCH, min_views=min_views)
    if done.get('cells'):
        cov.cells[:] = 99
    if done.get('tilts'):
        cov.tilt = dict.fromkeys(cov.tilt, 9)
    return cov, Guide(cov)


def take(cov, g, pts, brief=False):
    cov.add(*pts)
    return g.accepted(*pts, brief=brief)


def test_board_poses_read_as_built():
    cov, _ = guide()
    for side in ('left', 'right', 'up', 'down'):
        _, dist, normal = cov.pose(board(face=side, deg=30)[0])
        assert abs(lean(normal, side) - 30) < 4, side
    # to the middle of the board (off the axis this lens's distortion adds up
    # to 9%; the real eyes' adds less)
    for z in (0.5, 1.2):
        assert abs(cov.pose(board(z=z)[0])[1] - READS * z) < 0.02
    # the whole pattern is 9 squares wide: 243 mm at 0.5 m through a ~193 px lens
    assert abs(board_px(board()[0]) - 193 * 0.243 / 0.5) < 8


def test_request_says_how_to_get_there_from_here():
    cov, g = guide()
    cov.cells[:] = 99
    cov.cells[:, 0, 0] = 0          # only the top left corner is missing
    g.reset(cov)
    text = g.request(board())
    assert text.startswith('Board at the very top, far to my left.')
    assert text.endswith('board width up and to my left.')
    assert 'Move it' not in g.request()             # no board in sight: the place alone
    assert g.request(board(0.3, 0.2)).endswith('up and to my left.')
    # on the spot (as far out as the whole pattern stays in view): nothing to move
    assert g.move(*board(-0.42, -0.26), 0, 0) is None


def test_a_view_that_did_not_count_is_told_why():
    cov, g = guide(cells=True)
    assert g.goal == ('tilt', 'left')
    assert 'face my left arm, about 30 degrees. 3 views' in g.request()
    text = take(cov, g, board(face='left', deg=10))
    assert re.fullmatch(r'1\. That was about 5 degrees\. I need 20 or more, '
                        r'facing my left arm\.', text)
    assert 'faces the other way' in take(cov, g, board(0.1, face='right', deg=30))
    text = take(cov, g, board(0.0, 0.05, face='left', deg=30))
    assert text == '3. Good. 2 more facing my left arm, somewhere else in my view.'


def test_distance_requests_give_the_move_and_where_it_ends():
    cov, g = guide(cells=True, tilts=True)
    assert g.goal == ('near', None)
    assert g.request().startswith('Close up: about 25 centimetres from my eyes. 3 views')
    assert (cm(0.0), cm(0.09), cm(0.62)) == ('5 centimetres', '10 centimetres',
                                             '60 centimetres')
    assert take(cov, g, board(z=0.6)) == (          # seen at 0.41 m
        '1. Not close enough. Come about 15 centimetres closer, '
        'to about 25 centimetres from my eyes.')
    assert take(cov, g, board(z=0.37)) == '2. Good. 2 more close up, somewhere else in my view.'
    cov.near = 9
    g.reset(cov)
    assert g.request().startswith('Farther back: about 75 centimetres from my eyes. 3 views')
    assert take(cov, g, board(0.1, z=0.6)) == (
        '3. Not far enough. Go back about 35 centimetres, '
        'to about 75 centimetres from my eyes.')


def test_a_board_too_far_away_is_not_taken_and_is_told_how_far_to_come():
    cov, g = guide()
    assert greeting(cov).startswith('Calibration started. Hold the board facing me, '
                                    'about 40 centimetres from my eyes')
    here, far = board(z=0.6), board(z=1.2)          # seen at 0.41 and 0.81 m
    assert cov.band() == (cov.WORK_M, cov.FAR_M)
    assert cov.too_far(here[0]) is None
    by = cov.too_far(far[0])
    assert abs(by - (READS * 1.2 - cov.WORK_M)) < 0.02
    g.seen(*far, 1.0)
    g.note('far', by=by)
    assert g.prompt(1.5) == ('Too far away. Come about 40 centimetres closer, '
                             'to about 40 centimetres from my eyes.')
    assert g.prompt(6.0).startswith('Board a bit above centre.')    # then the request
    # far views are taken once they are asked for, up to MAX_M
    cov.cells[:] = 99
    cov.tilt = dict.fromkeys(cov.tilt, 9)
    cov.near = 9
    g.reset(cov)
    assert g.goal == ('far', None) and cov.band() == (cov.FAR_ASK_M, cov.MAX_M)
    assert cov.too_far(far[0]) is None
    assert take(cov, g, far) == '1. Good. 2 more far back, somewhere else in my view.'
    by = cov.too_far(board(z=1.5)[0])               # seen at 1.02 m
    assert abs(by - (READS * 1.5 - cov.FAR_ASK_M)) < 0.02
    g.note('far', by=by)
    assert g.prompt(9.0) == ('Too far away. Come about 25 centimetres closer, '
                             'to about 75 centimetres from my eyes.')


def test_phase_changes_are_announced_and_fill_views_name_the_weak_spot():
    cov, g = guide(min_views=3, cells=True, tilts=True)
    cov.near, cov.far = 2, 9
    cov.cells[:, 3, 4] = 50
    g.reset(cov)
    text = take(cov, g, board(z=0.3))
    assert text == ('1. Close-ups done. 2 more views, anything new. '
                    'I have the least at the very bottom, far to my right.')
    assert take(cov, g, board(0.1)).startswith('2. 1 more view, anything new.')
    assert take(cov, g, board(0.2)) is None         # enough: the node solves


def test_silence_gets_the_reason_then_the_request():
    cov, g = guide()
    assert g.prompt(0.0) is None                    # no frames yet
    g.note('lost', missing=['left', 'right'])
    assert g.prompt(0.0) == ('Show me the board: facing me, '
                             'about 40 centimetres from my eyes.')
    here = board()
    g.seen(*here, 10.0)
    g.note('moving', ratio=2.0)
    assert g.prompt(10.5) == 'Nearly. Hold it a little steadier.'   # a new reason: at once
    assert g.prompt(15.0).startswith('Board a bit above centre.')   # the same: the request
    g.note('moving', ratio=8.0)
    assert g.prompt(20.0) == 'Hold the board still.'
    g.prompt(25.0)
    assert 'Brace your elbows' in g.prompt(30.0)
    for _ in range(6):
        g.note('similar')
    g.seen(*board(0.3, 0.2), 40.0)
    text = g.prompt(40.5)
    assert text.startswith('I already have that view. Move it') and 'up and to my left' in text


def test_a_lost_board_is_explained_from_where_it_was_last_seen():
    cov, g = guide()
    g.seen(*board(-0.55, 0.0), 1.0)                 # at the left edge of the left eye
    g.note('lost', missing=['right'])
    assert g.prompt(2.0).startswith('The board is leaving my view on my left.')
    cov, g = guide()
    g.seen(*board(face='up', deg=55), 4.0)
    g.note('lost', missing=['left', 'right'])
    assert 'tilted too far' in g.prompt(5.0)
    cov, g = guide()
    g.seen(*board(), 7.0)
    g.note('lost', missing=['left'])
    assert g.prompt(8.0).startswith("My left eye can't see the whole board.")
    assert g.prompt(9.0).startswith('Board ')
    assert g.prompt(10.0).startswith("My left eye still can't see it.")
    cov, g = guide()
    g.seen(*board(z=1.2), 11.0)                     # too far when it was last found
    g.note('lost', missing=['left', 'right'])
    assert g.prompt(12.0).startswith('Too far away. Come about 40 centimetres closer')


def test_while_he_is_talking_only_the_count_is_said():
    cov, g = guide()
    assert take(cov, g, board(), brief=True) == '1.'
    assert g.prompt(1.0).startswith('Board ')       # the request he owed
