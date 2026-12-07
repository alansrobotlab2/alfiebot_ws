"""
Household sound events from AudioSet scores (no ROS here).

sound_node runs AST over the last 3 s of microphone audio every second and
hands the 527 sigmoid scores here. EVENTS maps Alfie's event names to the
AudioSet classes behind them and a threshold; EventGate turns per-window
scores into events: a label fires when its best class passes the threshold
in ``need`` consecutive windows (2 for alarms, which beep, so one beep isn't
an alarm; 1 for short sounds like a knock), then stays quiet ``cooldown_s``.
"""
import time

import numpy as np

ALARM_TONE = 'Alarm tone (beeping at ~3 kHz)'
ALARM_BAND = (2800.0, 3600.0)
ALARM_INDEX = 527                 # appended after AudioSet's 527 classes

# name: (AudioSet classes, threshold, windows needed, cooldown s)
EVENTS = {
    'doorbell': (('Doorbell', 'Ding-dong'), 0.3, 1, 30.0),
    'knock': (('Knock',), 0.35, 1, 20.0),
    'dog_bark': (('Bark', 'Bow-wow', 'Yip', 'Growling', 'Howl'), 0.35, 1, 30.0),
    'smoke_alarm': (('Smoke detector, smoke alarm', 'Fire alarm'), 0.3, 2, 60.0),
    'glass_break': (('Shatter',), 0.35, 1, 30.0),   # not 'Glass': clinking dishes
    'baby_cry': (('Baby cry, infant cry',), 0.35, 2, 60.0),
    'scream': (('Screaming',), 0.4, 1, 30.0),
    'phone_ring': (('Telephone bell ringing', 'Ringtone'), 0.35, 2, 60.0),
    'appliance_beep': (('Beep, bleep', 'Microwave oven'), 0.45, 2, 120.0),
    'water_running': (('Water tap, faucet',), 0.45, 3, 300.0),
    # Piezo alarms (smoke, CO) beep at ~3.1 kHz. AST often hears a synthetic
    # T3 pattern as just 'Beep, bleep': ALARM_TONE is that score when the
    # window's strongest tone sits in ALARM_BAND (sound_node adds it). Four
    # windows in a row: a microwave stops sooner.
    'alarm_beeping': ((ALARM_TONE,), 0.4, 4, 60.0),
}
URGENT = ('smoke_alarm', 'alarm_beeping', 'glass_break', 'scream')
SAY = {
    'doorbell': "Someone's at the door: I heard the doorbell",
    'knock': 'I heard knocking',
    'dog_bark': 'I hear barking',
    'smoke_alarm': 'I hear a smoke alarm!',
    'glass_break': 'I heard glass breaking!',
    'baby_cry': 'I hear a baby crying',
    'scream': 'I heard someone scream!',
    'phone_ring': "There's a phone ringing",
    'appliance_beep': 'Something is beeping, maybe a timer',
    'water_running': "I've heard water running for a while",
    'alarm_beeping': 'I hear an alarm beeping, maybe a smoke alarm!',
}


def class_index(id2label):
    """{event: [(class index, class name)]} for the model's label table
    (plus ALARM_TONE at ALARM_INDEX)."""
    by_name = {v: int(k) for k, v in id2label.items()}
    by_name[ALARM_TONE] = ALARM_INDEX
    out = {}
    for ev, (classes, *_) in EVENTS.items():
        idx = [(by_name[c], c) for c in classes if c in by_name]
        if idx:
            out[ev] = idx
    return out


class EventGate:
    def __init__(self, index, events=EVENTS, clock=time.monotonic):
        self.index, self.events, self.clock = index, events, clock
        self.streak = {}
        self.quiet_until = {}

    def update(self, scores):
        """Scores (527,) of one window -> [(event, class, score)] that fire now."""
        now = self.clock()
        fired = []
        for ev, idx in self.index.items():
            _, thr, need, cooldown = self.events[ev]
            i, cls = max(idx, key=lambda ic: scores[ic[0]])
            s = float(scores[i])
            if s < thr:
                self.streak[ev] = 0
                continue
            self.streak[ev] = self.streak.get(ev, 0) + 1
            if self.streak[ev] >= need and now >= self.quiet_until.get(ev, 0.0):
                fired.append((ev, cls, s))
                self.quiet_until[ev] = now + cooldown
                self.streak[ev] = 0
        return fired


def dominant_tone(wav, rate=16000):
    """(frequency Hz, tonality 0..1) of the strongest spectral peak: the
    peak's share of the spectrum's energy within +-50 Hz of it."""
    if len(wav) < 1024:
        return 0.0, 0.0
    spec = np.abs(np.fft.rfft(wav * np.hanning(len(wav)))) ** 2
    freqs = np.fft.rfftfreq(len(wav), 1.0 / rate)
    spec[freqs < 200] = 0.0
    i = int(np.argmax(spec))
    near = np.abs(freqs - freqs[i]) <= 50.0
    total = float(spec.sum())
    return float(freqs[i]), (float(spec[near].sum()) / total if total > 0 else 0.0)


def with_alarm_tone(scores, wav, beep_index, rate=16000):
    """AST scores with ALARM_TONE appended: the 'Beep, bleep' score when the
    window's strongest tone is a clean one in ALARM_BAND, else 0."""
    f, tonal = dominant_tone(wav, rate)
    alarm = float(scores[beep_index]) if (ALARM_BAND[0] <= f <= ALARM_BAND[1]
                                          and tonal >= 0.3) else 0.0
    return np.append(scores, alarm)
