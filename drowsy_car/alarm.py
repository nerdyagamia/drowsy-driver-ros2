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
        self._gen = 0                     # bumps on every on/off so stale loops exit
        self._lock = threading.Lock()
        self._thread = None
        self._proc = None
        self._speech = None
        self.spoken = shutil.which('spd-say') is not None

    @property
    def active(self):
        return self._on

    def set(self, on):
        on = bool(on)
        with self._lock:
            if on == self._on:
                return
            self._on = on
            self._gen += 1
            gen = self._gen
            if on:
                self._thread = threading.Thread(target=self._loop, args=(gen,), daemon=True)
                self._thread.start()
                if self.spoken:
                    self._speech = subprocess.Popen(
                        ['spd-say', '-w', '-r', '20', 'Wake up! You are falling asleep. Pulling over.'],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
            # off: stop the beeps and the spoken warning immediately
            self._kill(self._proc)
            self._proc = None
            if self._speech is not None:
                self._kill(self._speech)
                self._speech = None
                try:                      # cancel what speech-dispatcher is still saying
                    subprocess.Popen(['spd-say', '-C'], stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL)
                except OSError:
                    pass

    @staticmethod
    def _kill(proc):
        if proc is not None and proc.poll() is None:
            try:
                proc.kill()
            except OSError:
                pass

    def _loop(self, gen):
        wait = threading.Event()
        while True:
            with self._lock:
                if gen != self._gen:
                    return
                if self.player is not None:
                    self._proc = subprocess.Popen(self.player + [self.path],
                                                  stdout=subprocess.DEVNULL,
                                                  stderr=subprocess.DEVNULL)
                    proc = self._proc
                else:
                    proc = None
            if proc is None:
                print('\a', end='', flush=True)
                wait.wait(0.5)
            else:
                proc.wait()

    def close(self):
        self.set(False)
