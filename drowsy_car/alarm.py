"""Laptop alarm sound: generates a beeping WAV once and loops it with aplay/pw-play."""
import os
import shutil
import subprocess
import tempfile
import threading
import wave

import numpy as np


def make_alarm_wav(path, rate=22050):
    t = np.arange(int(rate * 0.9)) / rate
    tone = np.zeros_like(t)
    for start, f in ((0.0, 1760.0), (0.3, 1320.0), (0.6, 1760.0)):
        m = (t >= start) & (t < start + 0.22)
        tone[m] = np.sin(2 * np.pi * f * t[m])
    tone *= 0.6
    data = (tone * 32767).astype(np.int16)
    with wave.open(path, 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(data.tobytes())


class Alarm:
    def __init__(self):
        self.path = os.path.join(tempfile.gettempdir(), 'drowsy_car_alarm.wav')
        if not os.path.isfile(self.path):
            make_alarm_wav(self.path)
        self.player = None
        for cand in (['pw-play'], ['paplay'], ['aplay', '-q']):
            if shutil.which(cand[0]):
                self.player = cand
                break
        self._on = False
        self._thread = None
        self._proc = None
        self.spoken = shutil.which('spd-say') is not None

    @property
    def active(self):
        return self._on

    def set(self, on):
        if on and not self._on:
            self._on = True
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()
            if self.spoken:
                subprocess.Popen(['spd-say', '-r', '20', 'Wake up! You are falling asleep. Pulling over.'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        elif not on and self._on:
            self._on = False
            if self._proc and self._proc.poll() is None:
                self._proc.terminate()

    def _loop(self):
        while self._on:
            if self.player is None:
                print('\a', end='', flush=True)
                threading.Event().wait(0.5)
                continue
            self._proc = subprocess.Popen(self.player + [self.path],
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self._proc.wait()

    def close(self):
        self.set(False)
