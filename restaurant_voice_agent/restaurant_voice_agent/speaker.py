"""NIA speech synthesis with Edge TTS and cancellable playback."""

import os
import sys
import queue
import subprocess
import threading
import time
import tempfile
import shutil

from pathlib import Path


class Speaker:

    def __init__(
        self,
        model,
        rate=140,
        length_scale=1.18,
        enabled=True,
        engine='edge',
        player='aplay',
        device='default',
        piper='piper'
    ):

        self.model = str(Path(model).expanduser())
        self.rate = rate
        self.scale = length_scale

        self.enabled = enabled
        self.engine = engine.lower()
        self.player = player
        self.device = device
        self.piper = piper

        # Edge TTS configuration
        self.edge_voice = os.getenv(
            'TTS_VOICE',
            'en-IN-NeerjaNeural'
        )

        self.edge_rate = os.getenv(
            'TTS_EDGE_RATE',
            '-10%'
        )

        self.edge_volume = os.getenv(
            'TTS_EDGE_VOLUME',
            '+0%'
        )

        self.edge_pitch = os.getenv(
            'TTS_EDGE_PITCH',
            '+0Hz'
        )

        self.edge_player = os.getenv(
            'TTS_PLAYER',
            'auto'
        )

        self.timeout = float(
            os.getenv('TTS_TIMEOUT_SEC', '25')
        )

        # Speech management
        self.lock = threading.RLock()
        self.q = queue.Queue()

        self.generation = 0
        self.pending = 0
        self.proc = None

        self.tail = 0.0
        self.closed = False

        print(
            f'TTS : engine={self.engine}, '
            f'voice={self.edge_voice}, '
            f'rate={self.edge_rate}',
            flush=True
        )

        self.worker = threading.Thread(
            target=self.run,
            daemon=True
        )

        self.worker.start()

    def speaking(self):

        with self.lock:
            return (
                self.pending > 0
                or time.monotonic() < self.tail
            )

    def say(self, text):

        print('NIA: ' + text, flush=True)

        if not self.enabled:
            return

        with self.lock:

            if self.closed:
                return

            self.pending += 1

            self.q.put(
                (self.generation, text)
            )

    def cancel(self):

        with self.lock:

            self.generation += 1
            self.pending = 0

            self.tail = time.monotonic() + 0.8

            if self.proc and self.proc.poll() is None:
                try:
                    self.proc.terminate()
                except ProcessLookupError:
                    pass

    def close(self):

        with self.lock:
            self.closed = True

        self.cancel()
        self.q.put(None)

    def execute(self, args, gen, text=None, timeout=None):

        with self.lock:

            if gen != self.generation or self.closed:
                return False

            self.proc = subprocess.Popen(
                args,
                stdin=(
                    subprocess.PIPE
                    if text is not None
                    else subprocess.DEVNULL
                ),
                stdout=subprocess.DEVNULL
            )

            proc = self.proc

        try:

            proc.communicate(
                input=(
                    (text + '\n').encode()
                    if text is not None
                    else None
                ),
                timeout=timeout or self.timeout
            )

        except subprocess.TimeoutExpired:

            proc.kill()
            proc.communicate()

            raise RuntimeError(
                f'{args[0]} timed out'
            )

        finally:

            with self.lock:

                if self.proc is proc:
                    self.proc = None

        with self.lock:

            if gen != self.generation or self.closed:
                return False

        if proc.returncode:

            raise RuntimeError(
                f'{args[0]} exited {proc.returncode}'
            )

        return True

    def play_mp3(self, filename, gen):

        selected = self.edge_player.lower()

        if selected == 'auto':

            if shutil.which('mpg123'):
                selected = 'mpg123'

            elif shutil.which('ffplay'):
                selected = 'ffplay'

            else:
                raise RuntimeError(
                    'No MP3 player available'
                )

        if selected == 'mpg123':

            exe = shutil.which('mpg123')

            if not exe:
                raise RuntimeError('mpg123 not found')

            args = [
                exe,
                '-q',
                filename
            ]

        elif selected == 'ffplay':

            exe = shutil.which('ffplay')

            if not exe:
                raise RuntimeError('ffplay not found')

            args = [
                exe,
                '-nodisp',
                '-autoexit',
                '-loglevel',
                'error',
                filename
            ]

        else:

            raise RuntimeError(
                f'Unsupported audio player: {selected}'
            )

        print(
            f'TTS : playing through {selected}',
            flush=True
        )

        return self.execute(
            args,
            gen,
            timeout=90
        )

    def speak_edge(self, text, tmp, gen):

        mp3 = str(
            Path(tmp) / 'speech.mp3'
        )

        args = [
            sys.executable,
            '-m',
            'edge_tts',
            '--voice',
            self.edge_voice,
            f'--rate={self.edge_rate}',
            f'--volume={self.edge_volume}',
            f'--pitch={self.edge_pitch}',
            '--text',
            text,
            '--write-media',
            mp3
        ]

        ok = self.execute(
            args,
            gen,
            timeout=self.timeout
        )

        if not ok:
            return

        if (
            not Path(mp3).is_file()
            or Path(mp3).stat().st_size == 0
        ):

            raise RuntimeError(
                'Edge TTS did not generate audio'
            )

        self.play_mp3(mp3, gen)

    def speak_piper(self, text, tmp, gen):

        wav = str(
            Path(tmp) / 'speech.wav'
        )

        if not Path(self.model).is_file():

            raise FileNotFoundError(
                self.model
            )

        ok = self.execute(
            [
                self.piper,
                '--model',
                self.model,
                '--output_file',
                wav,
                '--length_scale',
                str(self.scale)
            ],
            gen,
            text
        )

        if ok:

            self.execute(
                [
                    self.player,
                    '-D',
                    self.device,
                    wav
                ],
                gen,
                timeout=90
            )

    def speak_espeak(self, text, tmp, gen):

        wav = str(
            Path(tmp) / 'speech.wav'
        )

        exe = (
            shutil.which('espeak-ng')
            or shutil.which('espeak')
        )

        if not exe:

            raise RuntimeError(
                'eSpeak is unavailable'
            )

        ok = self.execute(
            [
                exe,
                '-v',
                'en-us+f3',
                '-s',
                str(self.rate),
                '-p',
                '50',
                '-w',
                wav,
                text
            ],
            gen
        )

        if ok:

            self.execute(
                [
                    self.player,
                    '-D',
                    self.device,
                    wav
                ],
                gen,
                timeout=90
            )

    def run(self):

        while True:

            item = self.q.get()

            if item is None:
                return

            gen, text = item

            try:

                with self.lock:

                    if gen != self.generation or self.closed:
                        continue

                with tempfile.TemporaryDirectory() as tmp:

                    if self.engine == 'edge':

                        self.speak_edge(
                            text,
                            tmp,
                            gen
                        )

                    elif self.engine == 'piper':

                        self.speak_piper(
                            text,
                            tmp,
                            gen
                        )

                    elif self.engine == 'espeak':

                        self.speak_espeak(
                            text,
                            tmp,
                            gen
                        )

                    else:

                        raise RuntimeError(
                            f'Unsupported TTS engine: '
                            f'{self.engine}'
                        )

            except Exception as e:

                print(
                    f'TTS error: {e}',
                    flush=True
                )

            finally:
                with self.lock:

                    if gen == self.generation:

                        self.pending = max(
                            0,
                            self.pending - 1
                        )

                        self.tail = (
                            time.monotonic() + 0.8
                        )