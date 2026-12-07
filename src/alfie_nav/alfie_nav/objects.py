"""
Where things were last seen on a map (no ROS here): "where are my keys?"

alfie_senses' objects_node looks for everyday things (keys, phone, remote,
glasses, soda cans, ...) whenever Alfie is localized and his head is still,
and records each one it finds with its map position and height. One JSON file
per map, next to the places: ``~/alfie_maps/<map>.objects.json``

    {"objects": {"keys": [{"x": .., "y": .., "z": .., "t": .., "score": ..,
                           "place": "kitchen"}]}}

Each label keeps up to MAX_SPOTS spots, newest first; a sighting within
MERGE_M of a spot replaces it. Like PlaceStore, every write re-reads the file
under a lock and replaces it atomically, so the agent and the node can share it.
"""
import difflib
import json
import os
import threading
import time

from alfie_nav.places import _stamp_of, normalize

MERGE_M = 0.5
MAX_SPOTS = 4
# Spoken names -> the label the detector uses.
SYNONYMS = {
    'key': 'keys', 'car keys': 'keys', 'house keys': 'keys',
    'cell phone': 'phone', 'cellphone': 'phone', 'mobile': 'phone', 'iphone': 'phone',
    'remote control': 'remote', 'tv remote': 'remote', 'clicker': 'remote',
    'eyeglasses': 'glasses', 'spectacles': 'glasses', 'sunglasses': 'glasses',
    'soda': 'soda can', 'can': 'soda can', 'coke': 'soda can', 'drink': 'soda can',
    'mug': 'cup', 'coffee cup': 'cup', 'purse': 'bag', 'handbag': 'bag',
    'computer': 'laptop', 'shoe': 'shoes', 'sneakers': 'shoes', 'coat': 'jacket',
    'headset': 'headphones', 'earbuds': 'headphones', 'ball': 'toy',
}


def map_path(map_name, map_dir='~/alfie_maps'):
    return os.path.join(os.path.expanduser(map_dir), f'{map_name}.objects.json')


def canonical(name):
    """'my car keys' -> 'keys'; unknown names come back normalized."""
    key = normalize(name)
    if key.startswith('the '):
        key = key[4:]
    if key in SYNONYMS:
        return SYNONYMS[key]
    if key.endswith('s') and key[:-1] in SYNONYMS:
        return SYNONYMS[key[:-1]]
    return key


class ObjectStore:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        self._lock = threading.Lock()
        self._data = {'objects': {}}
        self._stamp = None
        self._load()

    def _load(self):
        try:
            stamp = _stamp_of(self.path)
        except OSError:
            return
        if stamp == self._stamp:
            return
        try:
            with open(self.path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return
        if isinstance(data, dict):
            self._data = {'objects': dict(data.get('objects') or {})}
            self._stamp = stamp

    def _save(self):
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        tmp = f'{self.path}.tmp{os.getpid()}'
        with open(tmp, 'w') as f:
            json.dump(self._data, f, indent=1, sort_keys=True)
        os.replace(tmp, self.path)
        try:
            self._stamp = _stamp_of(self.path)
        except OSError:
            self._stamp = None

    def labels(self):
        with self._lock:
            self._load()
            return sorted(self._data['objects'])

    def add(self, label, x, y, z, score, place=None, t=None):
        """Record a sighting; returns the label stored."""
        key = canonical(label)
        if not key:
            raise ValueError('an object needs a label')
        entry = {'x': round(float(x), 3), 'y': round(float(y), 3), 'z': round(float(z), 3),
                 'score': round(float(score), 3), 't': float(t or time.time()),
                 'place': place}
        with self._lock:
            self._load()
            spots = [s for s in self._data['objects'].get(key, [])
                     if (s['x'] - entry['x']) ** 2 + (s['y'] - entry['y']) ** 2 >= MERGE_M ** 2]
            spots.insert(0, entry)
            spots.sort(key=lambda s: -s.get('t', 0.0))
            self._data['objects'][key] = spots[:MAX_SPOTS]
            self._save()
        return key

    def resolve(self, name):
        """The stored label a spoken name means, or None."""
        key = canonical(name)
        with self._lock:
            self._load()
            labels = list(self._data['objects'])
        if key in labels:
            return key
        close = difflib.get_close_matches(key, labels, n=1, cutoff=0.75)
        return close[0] if close else None

    def where(self, name):
        """Spots of ``name``, newest first ([] if never seen)."""
        key = self.resolve(name)
        if key is None:
            return []
        with self._lock:
            return [dict(s) for s in self._data['objects'].get(key, [])]

    def forget(self, name, near=None, radius=MERGE_M):
        """Drop ``name`` (only the spot near (x, y) if given: it wasn't there)."""
        key = self.resolve(name)
        if key is None:
            return False
        with self._lock:
            self._load()
            spots = []
            if near is not None:
                spots = [s for s in self._data['objects'].get(key, [])
                         if (s['x'] - near[0]) ** 2 + (s['y'] - near[1]) ** 2 > radius ** 2]
            if spots:
                self._data['objects'][key] = spots
            else:
                self._data['objects'].pop(key, None)
            self._save()
        return True
