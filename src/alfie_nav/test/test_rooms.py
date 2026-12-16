"""Rooms on the map: the outlines, where to stand in one, and the place lookup."""
import json
import math

import numpy as np
import pytest

from alfie_nav import mapedit as me
from alfie_nav import rooms as rm
from alfie_nav.keepout import ZoneStore

RES = 0.05


def square(x0, y0, x1, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def house():
    """Two 4 x 4 m rooms side by side (x 0..4 and 4..8), a wall between them
    with a 1 m door at y 1.5..2.5; a third room at x 8..12 with no door."""
    data = np.zeros((int(4 / RES), int(12 / RES)), np.int8)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
    col = int(4 / RES)
    data[:, col:col + 2] = 100
    data[int(1.5 / RES):int(2.5 / RES), col:col + 2] = 0
    data[:, 2 * col:2 * col + 2] = 100
    return data


ROOMS = [{'name': 'Kitchen', 'points': square(0, 0, 4, 4), 'spot': None},
         {'name': 'the office', 'points': square(4.1, 0, 8, 4), 'spot': None},
         {'name': 'garage', 'points': square(8.1, 0, 12, 4), 'spot': None}]


def clearance(data, x, y):
    jj, ii = np.nonzero(data >= 100)
    return np.hypot((ii + .5) * RES - x, (jj + .5) * RES - y).min()


# --- outlines ---------------------------------------------------------------------------

def test_names_are_the_ones_people_say():
    got = rm.validate_areas(ROOMS, 'room')
    assert sorted(got) == ['garage', 'kitchen', 'office']


@pytest.mark.parametrize('area, why', [
    ({'name': '', 'points': square(0, 0, 1, 1)}, 'no name'),
    ({'name': 'the', 'points': square(0, 0, 1, 1)}, 'no name'),
    ({'name': 'all', 'points': square(0, 0, 1, 1)}, "can't be a name"),
    ({'name': 'a b', 'points': [[0, 0], [1, 1]]}, 'corners'),
    ({'name': 'a b', 'points': square(0, 0, .1, .1)}, 'too small'),
    ({'name': 'a b', 'points': [[0, 0], [2, 2], [2, 0], [0, 3]]}, 'crosses itself'),
    ({'name': 'a b', 'points': [[0, 0], [float('nan'), 2], [2, 0]]}, 'not a number'),
    ({'name': 'a b', 'points': square(0, 0, 1, 1), 'spot': [5, 5, 0]}, 'outside'),
])
def test_bad_outlines_are_refused_with_a_reason(area, why):
    with pytest.raises(ValueError, match=why):
        rm.validate_areas([area], 'room')


def test_two_rooms_of_one_name_are_refused():
    with pytest.raises(ValueError, match='two rooms'):
        rm.validate_areas([ROOMS[0], {**ROOMS[1], 'name': 'The Kitchen'}], 'room')


def test_a_room_can_have_several_names():
    got = rm.validate_areas([{**ROOMS[0], 'name': 'Family Room,the  Den , , den'}], 'room')
    assert list(got) == ['family room'] and got['family room']['also'] == ['den']
    assert rm.validate_areas(ROOMS, 'room')['kitchen']['also'] == []
    with pytest.raises(ValueError, match='two rooms are called "den"'):
        rm.validate_areas([{**ROOMS[0], 'name': 'family room, den'},
                           {**ROOMS[1], 'name': 'office, den'}], 'room')
    with pytest.raises(ValueError, match='"start" can\'t be a name'):
        rm.validate_areas([{**ROOMS[0], 'name': 'hall, start'}], 'room')
    with pytest.raises(ValueError, match='no name'):
        rm.validate_areas([{**ROOMS[0], 'name': ' , the'}], 'room')
    # a no-go zone has one name, whatever is in it
    assert list(rm.validate_areas([{**ROOMS[0], 'name': 'stairs, up'}], 'no-go zone')) == \
        ['stairs, up']


def test_an_l_shape_does_not_cross_itself():
    ell = [[0, 0], [4, 0], [4, 1], [1, 1], [1, 4], [0, 4]]
    assert not rm.crosses_itself(ell)
    assert rm.contains(ell, 0.5, 3) and not rm.contains(ell, 3, 3)
    assert rm.contains(ell, *rm._middle(ell))        # its centroid is outside


def test_room_at_prefers_the_inner_one_and_takes_the_doorway():
    rooms = rm.validate_areas(ROOMS + [{'name': 'pantry', 'points': square(0, 0, 1, 1)}], 'room')
    assert rm.room_at(rooms, .5, .5) == 'pantry'
    assert rm.room_at(rooms, 2, 2) == 'kitchen'
    assert rm.room_at(rooms, 4.07, 2) == 'office'    # in the doorway: the nearer one
    assert rm.room_at(rooms, 2, 4.3) == 'kitchen'    # against the wall, from outside
    assert rm.room_at(rooms, 2, 6) is None


# --- the file ---------------------------------------------------------------------------

def test_store_round_trip_and_stale_save(tmp_path):
    path = tmp_path / 'home.rooms.json'
    store = rm.RoomStore(path)
    assert store.rooms() == {} and store.save(ROOMS, base_rev=0) == 1
    other = rm.RoomStore(path)
    assert other.rooms()['office']['points'][0] == [4.1, 0.0]
    assert other.save(ROOMS[:1], base_rev=1) == 2
    with pytest.raises(ValueError, match='changed on the robot'):
        store.save(ROOMS, base_rev=1)
    assert sorted(store.rooms()) == ['kitchen']


def test_other_names_survive_the_file_and_old_files_have_none(tmp_path):
    path = tmp_path / 'home.rooms.json'
    rm.RoomStore(path).save([{**ROOMS[0], 'name': 'family room, living room, den'}, ROOMS[1]])
    assert rm.RoomStore(path).rooms()['family room']['also'] == ['living room', 'den']
    doc = json.loads(path.read_text())
    for r in doc['rooms'].values():
        del r['also']
    path.write_text(json.dumps(doc))
    assert [r['also'] for r in rm.RoomStore(path).rooms().values()] == [[], []]


def test_a_broken_file_keeps_the_rooms_we_had(tmp_path):
    path = tmp_path / 'home.rooms.json'
    store = rm.RoomStore(path)
    store.save(ROOMS)
    path.write_text('{"rooms": {"kitchen": ')
    assert len(store.rooms()) == 3 and 'home.rooms.json' in store.error


def test_zones_save_is_refused_when_the_agent_added_one_meanwhile(tmp_path):
    zones = ZoneStore(tmp_path / 'z.json')
    rev = zones.rev()
    ZoneStore(tmp_path / 'z.json').add('stairs', square(0, 0, 1, 1))     # "don't go past here"
    with pytest.raises(ValueError, match='changed on the robot'):
        zones.replace({'porch': square(2, 2, 3, 3)}, base_rev=rev)
    assert list(zones.zones()) == ['stairs']
    zones.replace({'porch': square(2, 2, 3, 3)}, basis={'blocks': [1, 2]}, base_rev=zones.rev())
    assert list(zones.zones()) == ['porch']
    zones.add('hall', square(5, 5, 6, 6))                  # keeps what the editor recorded
    assert json.loads((tmp_path / 'z.json').read_text())['basis'] == {'blocks': [1, 2]}


# --- where to stand -----------------------------------------------------------------------

def test_spots_are_in_the_room_clear_of_walls_and_the_first_is_central():
    data = house()
    got = rm.pick_spots(data, (0, 0), RES, square(4.1, 0, 8, 4), robot=(1, 1, 0))
    assert len(got) == rm.MAX_SPOTS
    assert math.hypot(got[0][0] - 6.05, got[0][1] - 2) < 0.6
    for x, y, _ in got:
        assert 4.1 < x < 8 and 0 < y < 4 and clearance(data, x, y) >= rm.STAND_CLEAR_M - RES
    for i, a in enumerate(got):
        assert all(math.hypot(a[0] - b[0], a[1] - b[1]) >= rm.SPOT_APART_M for b in got[:i])
    # he arrives facing the way he came, not turning on the spot
    assert got[0][2] == pytest.approx(math.atan2(got[0][1] - 1, got[0][0] - 1))


def test_furniture_in_the_middle_is_walked_round():
    data = house()
    data[int(1.2 / RES):int(2.8 / RES), int(5.2 / RES):int(6.8 / RES)] = 70     # a soft table
    x, y, _ = rm.pick_spots(data, (0, 0), RES, square(4.1, 0, 8, 4), robot=(1, 1, 0))[0]
    assert not (5.2 - .2 < x < 6.8 + .2 and 1.2 - .2 < y < 2.8 + .2)


def test_no_spot_in_a_zone_or_past_one():
    data = house()
    zone = {'z': square(4.1, 0, 6.1, 4)}              # right behind the door
    room = square(4.1, 0, 8, 4)
    assert rm.pick_spots(data, (0, 0), RES, room, zone, robot=(7, 2, 0))[0][0] > 6.1
    assert rm.pick_spots(data, (0, 0), RES, room, zone, robot=(1, 1, 0)) == []


def test_a_room_without_a_way_in_has_no_spots():
    data = house()
    garage = square(8.1, 0, 12, 4)
    assert rm.pick_spots(data, (0, 0), RES, garage, robot=(1, 1, 0)) == []
    assert rm.pick_spots(data, (0, 0), RES, garage)         # not known where he is: any will do


def test_unseen_floor_under_the_robot_does_not_cut_him_off():
    data = house()
    data[int(.8 / RES):int(1.2 / RES), int(.8 / RES):int(1.2 / RES)] = -1
    assert rm.pick_spots(data, (0, 0), RES, square(4.1, 0, 8, 4), robot=(1, 1, 0))


def test_the_chosen_spot_comes_first_unless_a_zone_covers_it():
    data, room = house(), square(4.1, 0, 8, 4)
    spot = [7.5, .5, 1.57]
    assert rm.pick_spots(data, (0, 0), RES, room, robot=(1, 1, 0), spot=spot)[0] == tuple(spot)
    got = rm.pick_spots(data, (0, 0), RES, room, {'z': square(7, 0, 8, 1)}, (1, 1, 0), spot)
    assert got and all(not (x > 7 and y < 1) for x, y, _ in got)


# --- going into a room --------------------------------------------------------------------

OFFICE = square(4.1, 0, 8, 4)


def test_he_stops_a_step_inside_the_door_facing_in():
    data = house()
    x, y, yaw = rm.arrive(data, (0, 0), RES, OFFICE, robot=(1, 1, 0))[0]
    assert 4.1 + .6 < x < 4.1 + 1.7 and 1 < y < 3           # the door is at x 4, y 1.5..2.5
    assert abs(yaw) < math.radians(45)                      # on into the room
    assert clearance(data, x, y) >= rm.STAND_CLEAR_M - RES


def test_he_stops_by_the_door_he_comes_through():
    data = house()
    col = int(4 / RES)
    data[int(1.5 / RES):int(2.5 / RES), col:col + 2] = 100      # two doors, at the ends
    data[int(.3 / RES):int(1.2 / RES), col:col + 2] = 0
    data[int(2.8 / RES):int(3.7 / RES), col:col + 2] = 0
    low = rm.arrive(data, (0, 0), RES, OFFICE, robot=(2, .7, 0))[0]
    high = rm.arrive(data, (0, 0), RES, OFFICE, robot=(2, 3.3, 0))[0]
    assert low[1] < 1.9 and high[1] > 2.1 and low[0] < 5.8 and high[0] < 5.8


def test_an_island_in_the_middle_does_not_matter():
    data = house()
    data[int(1.0 / RES):int(3.0 / RES), int(5.7 / RES):int(7.0 / RES)] = 100
    x, y, _ = rm.arrive(data, (0, 0), RES, OFFICE, robot=(1, 1, 0))[0]
    assert 4.7 < x < 5.5 and clearance(data, x, y) >= rm.TIGHT_CLEAR_M


def test_his_spot_is_the_only_place_he_goes_unless_a_zone_covers_it():
    data, spot = house(), [7.5, .5, 1.57]
    assert rm.arrive(data, (0, 0), RES, OFFICE, robot=(1, 1, 0), spot=spot) == [tuple(spot)]
    got = rm.arrive(data, (0, 0), RES, OFFICE, {'z': square(7, 0, 8, 1)}, (1, 1, 0), spot)
    assert got[0][0] < 5.8 and tuple(spot) not in got


def test_looking_for_someone_starts_at_the_door_and_goes_on_to_the_spot():
    data, spot = house(), [7.5, .5, 1.57]
    got = rm.arrive(data, (0, 0), RES, OFFICE, robot=(1, 1, 0), spot=spot, looking=True)
    assert got[0][0] < 5.8 and got[1] == tuple(spot) and len(got) > 2


def test_in_the_room_already_he_stays():
    me_ = (6.5, 2.5, .3)
    assert rm.arrive(house(), (0, 0), RES, OFFICE, robot=me_)[0] == me_
    # in the doorway he is not: a step further in
    assert rm.arrive(house(), (0, 0), RES, OFFICE, robot=(4.2, 2, 0))[0][0] > 4.2 + .6


def test_a_way_that_cuts_the_corner_of_a_room_is_not_the_way_in():
    """The outline reaches through the door: he is in when he stays in."""
    data = house()
    ell = [[2, 1], [2.6, 1], [2.6, 3.9], [4.1, 3.9], [4.1, 0], [8, 0], [8, 4], [2, 4]]
    x, _, _ = rm.arrive(data, (0, 0), RES, ell, robot=(1, 2, 0))[0]
    assert x > 4.6


def test_a_room_too_shallow_for_a_step_uses_its_open_floor():
    data = house()
    strip = square(4.1, 0, 4.9, 4)
    got = rm.arrive(data, (0, 0), RES, strip, robot=(1, 1, 0))
    assert got and all(4.1 < x < 4.9 for x, _, _ in got)


def test_no_way_in_is_nowhere_to_go_and_no_robot_is_no_step():
    data = house()
    assert rm.arrive(data, (0, 0), RES, square(8.1, 0, 12, 4), robot=(1, 1, 0)) == []
    assert rm.arrive(data, (0, 0), RES, OFFICE)[0][:2] == \
        rm.pick_spots(data, (0, 0), RES, OFFICE)[0][:2]


# --- rooms as places --------------------------------------------------------------------

def mapped(tmp_path, grid=True, robot=(1, 1, 0)):
    store = rm.RoomStore(tmp_path / 'r.json')
    data = house()
    store.save(ROOMS, basis=me.basis(data, (0, 0), RES))
    said = []
    got = (data, (0, 0), RES) if grid else None
    places = rm.MappedPlaces(tmp_path / 'p.json', store, ZoneStore(tmp_path / 'z.json'),
                             grid=lambda: got, robot=lambda: robot, log=said.append)
    return places, store, said


def test_rooms_are_places(tmp_path):
    places, _, _ = mapped(tmp_path)
    places.add('the couch', 1.0, 3.0, 0.0)
    places.add('office', 1.5, 1.0, 0.0)       # taught standing in the wrong room
    assert places.names() == ['couch', 'garage', 'kitchen', 'office']
    assert places.resolve('my Kitchin') == 'kitchen'
    assert 4.1 < places.poses('the office')[0][0] < 8
    assert places.poses('couch') == [(1.0, 3.0, 0.0)]
    assert places.nearest(7.9, 3.9) == ('office', 0.0)
    assert places.nearest(1.0, 2.9) == ('kitchen', 0.0)      # the room, not the couch in it
    assert places.in_room('office', 5, 1) and not places.in_room('office', 3, 1)
    assert places.in_room('couch', 1, 3) is None


def test_any_name_of_a_room_finds_it(tmp_path):
    places, store, _ = mapped(tmp_path)
    store.save([{**ROOMS[0], 'name': 'family room, living room'}, ROOMS[1]],
               basis=store.doc()['basis'])
    places.add('living room', 1.0, 1.0, 0.0)       # taught by its other name
    places.add('couch', 1.0, 3.0, 0.0)
    assert places.names() == ['couch', 'family room', 'office']       # once, not twice
    assert places.resolve('the Living Room') == 'family room'
    assert places.resolve('livingroom') == 'family room'              # misheard
    assert places.poses('living room') == places.poses('family room')
    assert 0 < places.poses('living room')[0][0] < 4
    assert places.is_room('living room') and places.in_room('living room', 1, 1)
    assert not places.in_room('living room', 5, 1) and places.in_room('couch', 1, 3) is None
    assert places.knows('living room') and not places.knows('livingroom')
    assert places.nearest(1.0, 1.0) == ('family room', 0.0)
    assert places.nearest(1.0, 6.0)[0] == 'couch'       # not the spot taught in the room


def test_spots_taught_under_either_name_count_without_a_grid(tmp_path):
    places, store, _ = mapped(tmp_path, grid=False)
    store.save([{**ROOMS[0], 'name': 'family room, den'}])
    places.add('den', 1.0, 1.0, 0.0)
    places.add('family room', 3.0, 3.0, 0.0)
    assert sorted(p[0] for p in places.poses('den')) == [1.0, 3.0]


def test_outside_every_room_is_not_the_nearest_room(tmp_path):
    places, _, _ = mapped(tmp_path)
    places.add('kitchen', 2.0, 3.5, 0.0)
    assert places.nearest(2.0, 6.0)[0] is None       # 2.5 m off: was "kitchen" through the wall
    places.add('porch', 2.0, 6.5, 0.0)
    assert places.nearest(2.0, 6.0)[0] == 'porch'


def test_last_seen_is_named_by_the_rooms_of_today(tmp_path):
    places, store, _ = mapped(tmp_path)
    places.saw('Dani', 5.0, 1.0, force=True)
    assert places.last_seen('dani')['place'] == 'office'
    store.save([{**ROOMS[1], 'name': 'studio'}], basis=store.doc()['basis'])
    assert places.last_seen('dani')['place'] == 'studio'


def test_no_way_in_still_gives_nav2_something_to_fail_on(tmp_path):
    places, _, _ = mapped(tmp_path)
    (x, y, _), = places.poses('garage')
    assert rm.contains(square(8.1, 0, 12, 4), x, y)


def test_places_know_how_to_arrive(tmp_path):
    places, _, _ = mapped(tmp_path)
    places.add('the couch', 1.0, 3.0, 0.0)
    assert 4.7 < places.arrive('the office')[0][0] < 5.8          # a step in, not the middle
    assert places.arrive('couch') == [(1.0, 3.0, 0.0)]
    assert len(places.arrive('office', looking=True)) > len(places.arrive('office')[:1])
    (x, y, _), = places.arrive('garage')                          # no way in: Nav2 says why
    assert rm.contains(square(8.1, 0, 12, 4), x, y)
    blind, _, _ = mapped(tmp_path, grid=False)
    assert blind.arrive('office') == blind.poses('office')


def test_without_a_grid_rooms_still_have_names_and_a_middle(tmp_path):
    places, _, _ = mapped(tmp_path, grid=False)
    assert places.nearest(5, 1) == ('office', 0.0)
    assert rm.contains(square(4.1, 0, 8, 4), *places.poses('office')[0][:2])


def test_rooms_of_another_map_are_not_used(tmp_path):
    store = rm.RoomStore(tmp_path / 'r.json')
    store.save(ROOMS, basis=me.basis(house(), (0, 0), RES))
    other = np.zeros((100, 300), np.int8)
    other[50, :] = 100
    said = []
    places = rm.MappedPlaces(tmp_path / 'p.json', store, grid=lambda: (other, (3, 3), RES),
                             log=said.append)
    places.add('kitchen', 1.0, 1.0, 0.5)
    assert places.names() == ['kitchen'] and places.poses('kitchen') == [(1.0, 1.0, 0.5)]
    assert places.names() and len(said) == 1 and 'rebuilt' in said[0]
