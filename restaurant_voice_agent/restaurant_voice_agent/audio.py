"""nia.py - Nia, the restaurant delivery robot (classic version).   python nia.py

This file is the robot's body:  microphone + Whisper (ears), speaker (mouth), TinyLlama (confirmation classifier),
and the link to the robot.  The delivery steps themselves are in context.py, the words she says are in commands.py,
how she understands people is in intents.py.   (nia_graph.py = the same steps run as a LangGraph.)

    python nia.py              normal run (microphone + voice)
    python nia.py --no-mic     type instead of talking
    python nia.py --no-voice   print only, do not speak
    python nia.py --mic-test   test the microphone and speech recognition
"""
from __future__ import annotations

import argparse
import os
import queue
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import traceback
import warnings
from collections import deque
from difflib import SequenceMatcher
from pathlib import Path

from . import intents as I


# --------------------------------------------------------------------------- .env helpers
def _clean_value(v: str) -> str:
    """'  abc   # note' -> 'abc'  |  '"a # b"' -> 'a # b'  |  'a#b' -> 'a#b'"""
    v = v.strip()
    m = re.match(r"""^(["'])(.*?)\1\s*(?:#.*)?$""", v)
    if m:
        return m.group(2)
    m = re.search(r"(^|\s)#", v)
    return (v[:m.start()] if m else v).strip()


def load_env() -> None:
    p = Path(__file__).with_name(".env")
    if not p.is_file():
        return
    for line in p.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, _, v = line.partition("=")
        os.environ.setdefault(k.strip(), _clean_value(v))


def _s(k: str, d: str = "") -> str:
    return os.environ.get(k, d).strip()


def _f(k: str, d: float) -> float:
    try:
        return float(_s(k) or d)
    except ValueError:
        return d


def _b(k: str, d: bool) -> bool:
    v = _s(k).lower()
    return d if not v else v in ("1", "true", "yes", "on")


def _tables(spec: str) -> set[int]:
    out: set[int] = set()
    for part in spec.split(","):
        part = part.strip()
        try:
            if "-" in part:
                a, b = part.split("-", 1)
                out.update(range(int(a), int(b) + 1))
            elif part:
                out.add(int(part))
        except ValueError:
            pass
    return out or set(range(1, 21))


# --------------------------------------------------------------------------- config  (.env keys; every one has a default)
class Cfg:
    def __init__(self) -> None:
        self.name = _s("ROBOT_NAME", "Nia")
        self.tables = _tables(_s("TABLES", "1-20"))
        self.kitchen_only = _b("LISTEN_KITCHEN_ONLY", True)  # while waiting at the kitchen, long chatter is thrown away
        self.cmd_max_sec = _f("CMD_MAX_SEC", 12)
        self.ready_min_logprob = _f("READY_MIN_LOGPROB", -2.0)

        # TinyLlama = the confirmation classifier (second opinion when the keyword rules cannot tell yes from no)
        self.local_llm_on = _b("LOCAL_LLM_ENABLED", True)
        self.local_model_id = _s("LOCAL_LLM_MODEL", "TinyLlama/TinyLlama-1.1B-Chat-v1.0")
        requested = _s("LOCAL_LLM_DEVICE", "cpu").lower()
        if requested not in ("cpu", "cuda", "auto"):
            raise ValueError("LOCAL_LLM_DEVICE must be cpu, cuda, or auto")
        self.local_llm_device = (("cuda" if _b("ALLOW_LLM_CUDA", False) else "cpu") if requested == "auto"
                                 else ("cuda" if requested == "cuda" and _b("ALLOW_LLM_CUDA", False) else "cpu"))
        self.local_llm_require_cuda = _b("LOCAL_LLM_REQUIRE_CUDA", False)
        self.llm_time = _f("LLM_NLU_MAX_SEC", 8)             # one classification may take at most this long

        # speech recognition
        self.whisper_model = _s("WHISPER_MODEL", "small")
        self.whisper_device = _s("WHISPER_DEVICE", "auto").lower()
        self.whisper_compute = _s("WHISPER_COMPUTE_TYPE", "auto").lower()
        self.whisper_require_cuda = _b("WHISPER_REQUIRE_CUDA", False)
        self.whisper_beam = max(1, min(3, int(_f("WHISPER_BEAM", 1))))
        self.whisper_cpu_threads = max(1, min(4, int(_f("WHISPER_CPU_THREADS", 2))))
        self.whisper_min_logprob = _f("WHISPER_MIN_LOGPROB", -2.0)
        lang = _s("WHISPER_LANGUAGE", "auto").lower()
        self.language = "" if lang in ("", "auto") else lang
        self.allowed_languages = {x.strip().lower() for x in _s("WHISPER_ALLOWED_LANGUAGES", "en,hi").split(",") if x.strip()}
        if self.whisper_model.endswith(".en"):
            self.language = "en"

        # microphone
        self.mic_device = _s("MIC_DEVICE", "auto")
        self.mic_auto = _b("MIC_AUTO_SWITCH", True)
        self.mic_probe_sec = _f("MIC_PROBE_SEC", 8)
        self.mic_min_rms = _f("MIC_MIN_RMS", 0.0012)
        self.mic_gain = _f("MIC_GAIN", 2.2)
        self.mic_debug = _b("MIC_DEBUG", False)              # true = also print LISTEN / ASR diagnostics

        # voice
        self.tts_rate = int(_f("TTS_RATE", 165))
        self.tts_voice = _s("TTS_VOICE").lower()
        self.tts_gender = _s("TTS_GENDER", "female").lower()

        # robot link:  sim = pretend robot in this terminal,  udp = your real robot program
        self.link = _s("ROBOT_LINK", "sim").lower()
        host, _, port = _s("ROBOT_CMD_ADDR", "127.0.0.1:5005").partition(":")
        self.cmd_addr = (host or "127.0.0.1", int(port or 5005))
        self.event_port = int(_f("ROBOT_EVENT_PORT", 5006))
        self.sim_travel = _f("SIM_TRAVEL_SEC", 6)


# --------------------------------------------------------------------------- mouth
# --------------------------------------------------------------------------- ears
_JUNK = re.compile(r"^(thanks for watching|thank you for watching|please subscribe|subtitles by.*|you|bye|\.+)\.?$", re.I)
# Real example phrases bias Whisper toward our vocabulary (numbers as digits, tray/table words).
_PROMPT = ("Nia restaurant delivery robot. Speak in English or Hindi; Hinglish may switch between both. "
           "Table 2. Table 4. Table number 12. Deliver to table 5. Tray has loaded. Food is loaded. "
           "Yes. Confirm yes. Yeah, I picked it up. I have collected. Not yet. Wait. No. "
           "Haan. Nahi. Table paanch.")


def list_input_devices() -> list:
    """[(index, name, default_sample_rate, is_default)] for every device that can record."""
    import sounddevice as sd
    try:
        default_in = sd.default.device[0]
    except Exception:
        default_in = None
    return [(i, d["name"], int(d["default_samplerate"]), i == default_in)
            for i, d in enumerate(sd.query_devices()) if d.get("max_input_channels", 0) > 0]


_BAD_MIC = (
    "stereo mix",
    "loopback",
    "what u hear",
    "monitor of",
    "wave out",
    "line out",
    "spdif",
    "hdmi",
    "nvidia jetson orin nano ape",
)


def auto_mic_candidates() -> list:
    """Every device that can record, best guess first: the system default, then real microphones
    (laptop array, headset, USB ...), skipping loopback / 'stereo mix' devices that never carry a voice."""
    import sounddevice as sd
    devs, apis = sd.query_devices(), sd.query_hostapis()
    try:
        default_in = sd.default.device[0]
    except Exception:
        default_in = -1

    def api_rank(i: int) -> int:                              # the same microphone is listed once per Windows audio API
        api = apis[devs[i]["hostapi"]]["name"].lower()
        return 9 if "wdm" in api else 0 if "mme" in api else 1 if "directsound" in api else 2 if "wasapi" in api else 3

    def looks_real(i: int) -> int:
        n = devs[i]["name"].lower()
        return 0 if any(w in n for w in ("mic", "array", "headset", "headphone", "usb", "webcam", "bluetooth")) else 1

    out = []
    if isinstance(default_in, int) and 0 <= default_in < len(devs) and devs[default_in]["max_input_channels"] > 0:
        out.append(default_in)
    ins = [i for i, d in enumerate(devs) if d["max_input_channels"] > 0
           and not any(w in d["name"].lower() for w in _BAD_MIC)]
    ins.sort(key=lambda i: (looks_real(i), api_rank(i), i))
    out += [i for i in ins if i not in out]
    return out


_MIC_WARNED: set = set()


def _warn_once(msg: str) -> None:
    if msg not in _MIC_WARNED:
        _MIC_WARNED.add(msg)
        print(msg, flush=True)


def resolve_mic(spec: str):
    """MIC_DEVICE from .env.  ''/'auto' = no preference (any connected microphone),  '3' = a number,  'usb' = part of a name.
    A number or name that does not exist on THIS computer is not an error any more: Nia just auto-detects."""
    spec = (spec or "").strip()
    if spec.lower() in ("", "auto", "default", "any"):
        return None
    inputs = list_input_devices()
    if spec.isdigit():
        if int(spec) in [i for i, *_ in inputs]:
            return int(spec)
        _warn_once(f"MIC : device number {spec} does not exist here - looking for any microphone instead.")
        return None
    low = spec.lower()
    for i, name, _, _ in inputs:
        if low in name.lower():
            return i
    _warn_once(f"MIC : no microphone matches MIC_DEVICE='{spec}' - looking for any microphone instead.")
    return None


class Ears:
    SR, BLOCK = 16000, 480                                   # 30 ms blocks at 16 kHz

    def __init__(self, cfg: Cfg, speaker: Speaker) -> None:
        self.cfg, self.speaker = cfg, speaker
        self.on_text = lambda text: None
        self.model = None
        self.np = None
        self._WhisperModel = None
        self.device = "cpu"
        self._audio: "queue.Queue" = queue.Queue(maxsize=1000)
        self._run = threading.Event()
        self._stream = None
        self.vad = None
        self.mic_name, self.mic_rate = "?", self.SR
        self.level = self.peak = 0.0
        self.heard = self.dropped = 0
        self.why = ""
        self.last_language = "unknown"
        self._last_listen_log = 0.0
        self._t0 = 0.0
        self.raw_peak = 0.0
        self.mic_index = None
        self._on_block = None
        self._dead: set = set()                              # devices that stayed silent
        self._scores: dict = {}
        self._auto_done = False
        self._last_reopen = 0.0
        self.capture_token = lambda: 0
        self.kitchen_only = lambda: False                    # NEW: main() replaces it with nia.kitchen_only

    # ---- heavy part: done in the background while you wait to press ENTER
    def load(self) -> None:
        import numpy as np
        from faster_whisper import WhisperModel
        self.np, self._WhisperModel = np, WhisperModel
        dev, ctype = self.cfg.whisper_device, self.cfg.whisper_compute
        if dev == "auto":
            try:
                import ctranslate2
                dev = "cuda" if ctranslate2.get_cuda_device_count() > 0 else "cpu"
            except Exception:
                dev = "cpu"
        if self.cfg.whisper_require_cuda and dev != "cuda":
            raise RuntimeError("WHISPER_REQUIRE_CUDA=true, but CTranslate2 reports no CUDA device. Build CUDA-enabled CTranslate2 for Jetson; the generic PyPI aarch64 wheel is CPU-only.")
        if dev == "cuda":
            try:
                import ctranslate2
                if ctranslate2.get_cuda_device_count() < 1:
                    raise RuntimeError("CTranslate2 CUDA runtime sees no CUDA device")
            except Exception as exc:
                raise RuntimeError(f"Whisper CUDA requested but CTranslate2 CUDA is unavailable: {exc}") from exc
        if ctype == "auto":
            ctype = "float16" if dev == "cuda" else "int8"
        try:
            self.model = WhisperModel(self.cfg.whisper_model, device=dev, compute_type=ctype,
                                       cpu_threads=self.cfg.whisper_cpu_threads, num_workers=1)
            list(self.model.transcribe(np.zeros(self.SR, dtype="float32"), beam_size=1)[0])   # proves GPU libs work
        except Exception as exc:
            if dev != "cuda" or self.cfg.whisper_require_cuda:
                raise RuntimeError(f"Whisper model failed on requested device={dev}, compute_type={ctype}: {exc}") from exc
            print(f"SPEECH_MODEL : GPU not usable ({str(exc)[:140]}) - using CPU", flush=True)
            import gc
            old_model, self.model = self.model, None
            del old_model
            gc.collect()
            dev, ctype = "cpu", "int8"
            self.model = WhisperModel(self.cfg.whisper_model, device=dev, compute_type=ctype,
                                       cpu_threads=self.cfg.whisper_cpu_threads, num_workers=1)
        self.device = f"{dev} {ctype}"

    # ---- microphone: ANY connected input device (laptop microphone, USB, headset ...)
    def candidates(self) -> list:
        """Devices to try, in order.  A MIC_DEVICE that really exists goes first; everything else follows."""
        out = []
        pinned = resolve_mic(self.cfg.mic_device)
        if pinned is not None:
            out.append(pinned)
        try:
            out += [d for d in auto_mic_candidates() if d not in out]
        except Exception:
            pass
        return out or [None]                                  # None = let PortAudio choose

    def _open_one(self, dev, on_block):
        import sounddevice as sd
        np = self.np
        info = sd.query_devices(dev, "input")
        native, last = int(info["default_samplerate"]), None
        for sr in dict.fromkeys((self.SR, native)):
            ratio = sr // self.SR if sr % self.SR == 0 else 0
            for ch in (1, 2):
                if ch > info["max_input_channels"]:
                    continue

                def cb(indata, frames, t, status, sr=sr, ratio=ratio):
                    x = indata[:, 0] if indata.shape[1] == 1 else indata.mean(axis=1)
                    if sr != self.SR:
                        if ratio:
                            x = x[:len(x) // ratio * ratio].reshape(-1, ratio).mean(axis=1)
                        else:
                            x = np.interp(np.linspace(0, len(x) - 1, self.BLOCK), np.arange(len(x)), x)
                    on_block(np.array(x, dtype="float32"))

                try:
                    stream = sd.InputStream(samplerate=sr, channels=ch, dtype="float32",
                                            blocksize=int(sr * 0.03), device=dev, callback=cb)
                    stream.start()
                    self.mic_name, self.mic_rate = info["name"], sr
                    return stream
                except Exception as exc:
                    last = exc
        raise RuntimeError(str(last))

    def open_stream(self, on_block, only=None):
        """Open the first microphone that works.  only=<index> forces one device (used by --mic-test and /mic next)."""
        order = [only] if only is not None else [d for d in self.candidates() if d not in self._dead] + \
                [d for d in self.candidates() if d in self._dead]
        last = None
        for dev in order:
            try:
                stream = self._open_one(dev, on_block)
                self.mic_index = dev
                return stream
            except Exception as exc:
                last = exc
                if self.cfg.mic_debug:
                    print(f"MIC : cannot open device {dev}: {exc}", flush=True)
        raise RuntimeError(f"cannot open any microphone ({last})")

    def start(self) -> None:
        np, gain = self.np, self.cfg.mic_gain

        def on_block(x) -> None:
            raw = float(np.sqrt(np.mean(x * x)))               # level BEFORE gain: tells a dead device from a quiet one
            if raw > self.raw_peak:
                self.raw_peak = raw
            if gain != 1.0:
                x = np.clip(x * gain, -1.0, 1.0)
            rms = float(np.sqrt(np.mean(x * x)))
            self.level = rms
            if rms > self.peak:
                self.peak = rms
            now = time.monotonic()
            if self.cfg.mic_debug and now - self._last_listen_log >= 10.0:
                self._last_listen_log = now
                threshold = self.vad.threshold() if self.vad else None
                threshold_text = f"{threshold:.4f}" if threshold is not None else "calibrating"
                listen_state = "voice-level signal" if threshold is not None and rms >= threshold else "waiting for voice / low signal"
                print(f"LISTEN : {listen_state}; microphone='{self.mic_name}'; signal={rms:.4f}; speech-start threshold={threshold_text}", flush=True)
            try:                                             # None = "Nia is speaking, mic muted"
                token = self.capture_token()
                self._audio.put_nowait((token, x) if token is not None and not self.speaker.speaking() else None)
            except queue.Full:
                pass

        self._on_block = on_block
        self._run.set()
        self._t0 = time.monotonic()
        self._stream = self.open_stream(on_block)
        threading.Thread(target=self._loop, daemon=True, name="nia-ears").start()

    def stop(self) -> None:
        self._run.clear()
        self._close_stream()

    def _close_stream(self) -> None:
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            except Exception:
                pass
            self._stream = None

    def switch_mic(self, why: str, manual: bool = False) -> None:
        """Leave the current microphone and open the next one.  After every device was tried, settle on the loudest."""
        cur = self.mic_index
        self._scores[cur] = max(self._scores.get(cur, 0.0), self.raw_peak)
        self._dead.add(cur)
        cands = self.candidates()
        rest = [d for d in cands if d not in self._dead]
        old = self.mic_name
        self._close_stream()
        if rest:
            target = rest[0]
        else:                                                # a full round and nothing carried a voice
            target = max(self._scores, key=self._scores.get) if self._scores else cands[0]
            self._dead.clear()
            self._auto_done = not manual
        self.raw_peak, self._t0 = 0.0, time.monotonic()
        try:
            self._stream = self.open_stream(self._on_block, only=target)
        except Exception:
            try:
                self._stream = self.open_stream(self._on_block)
            except Exception as exc:
                print(f"MIC : no microphone can be opened ({exc}).  Plug one in - Nia keeps looking.", flush=True)
                self._last_reopen = time.monotonic()
                return
        print(f"MIC : {why} on '{old}' -> now using '{self.mic_name}'"
              + ("" if rest else "  (every microphone tried - staying on the best one)"), flush=True)

    def rescan(self) -> None:
        """Make PortAudio notice microphones that were plugged in / removed after Nia started."""
        self._close_stream()
        try:
            import sounddevice as sd
            sd._terminate()
            sd._initialize()
        except Exception:
            pass

    def _watch(self) -> None:
        """Runs ~5x per second: reconnect when the microphone disappears, move on when one stays dead."""
        if not self._run.is_set():
            return
        now = time.monotonic()
        if self._stream is None or not getattr(self._stream, "active", True):
            if now - self._last_reopen > 3:
                self._last_reopen = now
                print("MIC : the microphone stopped (unplugged?) - looking for a connected one ...", flush=True)
                self.rescan()
                self._dead.clear()
                try:
                    self._stream = self.open_stream(self._on_block)
                    self.raw_peak, self._t0, self._auto_done = 0.0, now, False
                    print(f"MIC : now using '{self.mic_name}'", flush=True)
                except Exception:
                    pass
            return
        if self.raw_peak >= 0.0002:
            self._auto_done = True                           # this one carries sound - stop probing
        elif (self.cfg.mic_auto and not self._auto_done and now - self._t0 > self.cfg.mic_probe_sec):
            self.switch_mic(f"no sound for {self.cfg.mic_probe_sec:.0f} s")

    def status(self) -> str:
        thr = self.vad.threshold() if self.vad else None
        need = f"needs > {thr:.4f} to start listening" if thr else "still learning the room noise"
        return (f"MIC : '{self.mic_name}' (device {self.mic_index}) {self.mic_rate} Hz | level now {self.level:.4f} | "
                f"loudest so far {self.peak:.4f} | {need} | speech heard {self.heard}x, nothing usable {self.dropped}x | "
                f"Whisper {self.device}\n      other microphones: "
                + (", ".join(f"{i}={n}" for i, n, _, _ in list_input_devices()) or "none")
                + "   (type /mic next to try the next one)")

    def _loop(self) -> None:
        self.vad = vad = _Vad(self.np, self.cfg.mic_min_rms)
        previous_token = None
        while self._run.is_set():
            try:
                blk = self._audio.get(timeout=0.2)
            except queue.Empty:
                self._watch()
                continue
            self._watch()
            if blk is None:
                vad.reset()
                continue
            token, blk = blk
            if token is None or token != self.capture_token():
                vad.reset()
                continue
            if token != previous_token:
                vad.reset()
                previous_token = token
            audio = vad.feed(blk)
            if audio is None:
                continue
            if self.kitchen_only():                          # NEW: idle in the kitchen -> throw room noise away BEFORE Whisper
                secs = len(audio) / self.SR
                if secs > self.cfg.cmd_max_sec:
                    self._noise_drop(f"{secs:.0f} s is too long for a command - people talking")
                    continue
            self.heard += 1
            if self.cfg.mic_debug:
                print(f"LISTEN : speech segment captured ({len(audio) / self.SR:.1f} s); recognising ...", flush=True)
            text = None
            try:
                text = self._transcribe(audio)
            except Exception as exc:
                if "cuda" in self.device and not self.cfg.whisper_require_cuda:
                    try:
                        import gc
                        old_model, self.model = self.model, None
                        del old_model
                        gc.collect()
                        try:
                            import torch
                            if torch.cuda.is_available():
                                torch.cuda.empty_cache()
                        except Exception:
                            pass
                        self.model = self._WhisperModel(
                            self.cfg.whisper_model, device="cpu", compute_type="int8",
                            cpu_threads=self.cfg.whisper_cpu_threads, num_workers=1)
                        self.device = "cpu int8"
                        text = self._transcribe(audio)
                    except Exception as exc2:
                        if _b("NIA_DEBUG", False):
                            print(f"EARS : speech recognition failed ({exc2})", flush=True)
                elif _b("NIA_DEBUG", False):
                    print(f"EARS : speech recognition failed ({exc})", flush=True)
            if text and token == self.capture_token() and not self.speaker.speaking():
                if self.cfg.mic_debug:
                    print(f"ASR : accepted speech (language={getattr(self, 'last_language', 'unknown')})", flush=True)
                self.on_text(text, token)
            else:
                self.dropped += 1
                if self.cfg.mic_debug:
                    print(f"ASR : ignored audio - {self.why or 'no reliable speech detected'}", flush=True)

    def _noise_drop(self, why: str) -> None:
        self.dropped += 1
        if self.cfg.mic_debug:
            print(f"EARS : ignored - {why}", flush=True)

    @staticmethod
    def _looks_like_noise_transcript(text: str) -> bool:
        """Reject obvious ASR loops/noise; do not reject normal short Hinglish speech."""
        raw = re.sub(r"\s+", "", text or "")
        if len(raw) >= 28 and len(set(raw)) <= 7:
            return True
        tokens = re.findall(r"[A-Za-z]+", (text or "").lower())
        if len(tokens) >= 5:
            counts = {t: tokens.count(t) for t in set(tokens)}
            if max(counts.values(), default=0) >= 5:
                return True
        letters = [ch for ch in (text or "") if ch.isalpha()]
        if letters:
            supported = sum(("a" <= ch.lower() <= "z") or ("\u0900" <= ch <= "\u097f") for ch in letters)
            if supported / len(letters) < 0.70:
                return True
        return False

    def _transcribe(self, audio) -> str:
        np, c = self.np, self.cfg
        self.why = ""
        if audio.size < self.SR * 0.3:
            self.why = "sound too short"
            return ""
        rms = float(np.sqrt(np.mean(np.square(audio))))
        if rms < max(0.0005, c.mic_min_rms * 0.65):
            self.why = f"too quiet (level {rms:.4f}) - raise MIC_GAIN or lower MIC_MIN_RMS in .env"
            return ""
        if rms < 0.05:                                       # controlled auto-gain for quieter laptop microphones
            audio = np.clip(audio * min(12.0, 0.06 / max(rms, 1e-4)), -1.0, 1.0)
        pad = np.zeros(int(self.SR * 0.2), dtype="float32")
        audio = np.concatenate([pad, audio, pad])
        segs, info = self.model.transcribe(
            audio, beam_size=c.whisper_beam, temperature=0.0, language=c.language or None,
            initial_prompt=_PROMPT, condition_on_previous_text=False,
            no_speech_threshold=0.60, log_prob_threshold=-1.5,
            compression_ratio_threshold=2.2, vad_filter=False)
        segs = list(segs)
        language = str(getattr(info, "language", "unknown") or "unknown").lower()
        self.last_language = language
        if c.allowed_languages and language not in c.allowed_languages and not c.language:
            self.why = f"ignored detected language '{language}' (allowed: {', '.join(sorted(c.allowed_languages))})"
            return ""
        min_lp = c.ready_min_logprob if self.kitchen_only() else c.whisper_min_logprob
        keep = [s for s in segs if s.no_speech_prob < 0.68 and s.avg_logprob > min_lp]
        text = " ".join(s.text.strip() for s in keep).strip()
        if text and self._looks_like_noise_transcript(text):
            self.why = "transcript looks like repeated or unsupported-script noise"
            return ""
        if not segs:
            self.why = "Whisper found no speech in it (noise, or too far from the microphone)"
        elif not keep:
            self.why = "Whisper was not confident: " + " ".join(s.text.strip() for s in segs)[:80]
        elif not text or _JUNK.match(text):
            self.why = f"looked like a Whisper hallucination ({text[:40]})"
            return ""
        elif len(text) > 0.7 * len(_PROMPT) and SequenceMatcher(None, I.norm(text), I.norm(_PROMPT)).ratio() > 0.85:
            self.why = f"Whisper just repeated its prompt ({text[:40]})"
            return ""
        return text


class _Vad:
    """Adaptive energy VAD with speech pre-roll and a conservative endpoint.

    Frames are 30 ms at 16 kHz. The room floor is learned from the opening
    0.6 s, then updated slowly only while Nia is not in speech. This avoids a
    loud fan permanently raising the start threshold.
    """

    def __init__(self, np, min_rms: float) -> None:
        self.np, self.min_rms = np, max(0.0005, float(min_rms))
        self.floor = None
        self.calib: list[float] = []
        self.pre: deque = deque(maxlen=10)  # 300 ms pre-roll, including calibration audio
        self.reset(keep_floor=False)

    def threshold(self):
        return None if self.floor is None else max(self.min_rms, self.floor * 1.8)

    def reset(self, keep_floor: bool = True) -> None:
        self.pre.clear()
        self.on = False
        self.loud = 0
        self.quiet = 0
        self.voiced = 0
        self.buf: list = []
        self.frames = 0
        if not keep_floor:
            self.floor = None
            self.calib = []

    def feed(self, blk):
        np = self.np
        if blk is None or not getattr(blk, "size", 0):
            return None
        rms = float(np.sqrt(np.mean(np.square(blk))))

        if self.floor is None:
            self.calib.append(rms)
            self.pre.append(blk)
            if len(self.calib) >= 10:  # 300 ms; keep these frames as pre-roll
                self.floor = min(0.004, max(0.0001, float(np.percentile(self.calib, 20))))
                threshold = self.threshold()
                loud_frames = [value for value in self.calib[-4:] if value >= threshold]
                # Do not lose the first 300 ms when someone starts speaking as Nia
                # starts listening. The buffered calibration audio is also sent to Whisper.
                if len(loud_frames) >= 2:
                    self.on = True
                    self.buf = list(self.pre)
                    self.voiced = len(loud_frames)
                    self.frames = len(self.buf)
                    self.quiet = 0
                    self.pre.clear()
            return None

        threshold = self.threshold()
        if not self.on:
            self.pre.append(blk)
            # Slowly follow the room only when the frame is below the speech threshold.
            if rms < threshold * 1.5:
                self.floor = 0.985 * self.floor + 0.015 * min(rms, 0.02)
                threshold = self.threshold()
            self.loud = self.loud + 1 if rms >= threshold else 0
            if self.loud >= 2:  # two adjacent frames, roughly 60 ms
                self.on = True
                self.buf = list(self.pre)
                self.voiced = self.loud
                self.quiet = 0
                self.frames = len(self.buf)
                self.pre.clear()
            return None

        self.buf.append(blk)
        self.frames += 1
        active_threshold = max(self.min_rms * 0.50, self.floor * 1.20)
        if rms >= active_threshold:
            self.quiet = 0
            self.voiced += 1
        else:
            self.quiet += 1

        # 0.54 s silence endpoint or 12 s safety cap.
        if self.quiet >= 18 or self.frames >= 400:
            audio = np.concatenate(self.buf)
            valid = self.voiced >= 5 and audio.size >= int(0.30 * 16000)
            if self.quiet < 18 and self.frames >= 400:
                self.floor = min(0.03, max(self.floor, 0.7 * float(np.median([rms]))))
            self.reset(keep_floor=True)
            return audio if valid else None
        return None


# --------------------------------------------------------------------------- TinyLlama: the confirmation classifier
class Brain:
    """TinyLlama has ONE job: when the keyword rules in intents.py cannot tell whether a person said YES or NO
    ("yeah that is done now", "sure, got it"), it reads the sentence and answers YES, NO or UNCLEAR.
    It is loaded in the background (visible in the terminal) and Nia never waits for it: not ready / too slow /
    rubbish answer = None, and Nia simply asks again."""

    _SYSTEM = ("You are the ears of a restaurant delivery robot. The robot asked a question and a person answered. "
               "Reply with exactly one word.\n"
               "YES = the person agrees, confirms, says the food is loaded, or says they picked up the food.\n"
               "NO = the person refuses, says not yet, or asks the robot to wait.\n"
               "UNCLEAR = anything else, or you cannot tell.")
    _ASK_TRAY = "Please pick up your food from the tray and say confirm yes."
    _ASK_LOAD = "Is the food loaded? Can I deliver to table 2? Say yes to confirm."
    _SHOTS = [
        (_ASK_TRAY, "yeah I got my food", "YES"),
        (_ASK_TRAY, "okay I have taken it, thank you", "YES"),
        (_ASK_TRAY, "give me one more minute", "NO"),
        (_ASK_TRAY, "where is the washroom", "UNCLEAR"),
        (_ASK_LOAD, "it is all loaded, go ahead", "YES"),
        (_ASK_LOAD, "no I am still packing the tray", "NO"),
        (_ASK_LOAD, "hello how are you", "UNCLEAR"),
    ]

    def __init__(self, cfg: Cfg) -> None:
        self.cfg = cfg
        self.torch = self.tokenizer = self.model = None
        self._lock = threading.Lock()                        # loading
        self._gen = threading.Lock()                         # one generation at a time
        self._ready = threading.Event()
        self._failed = ""

    # ---- loading (progress bar stays visible)
    def load(self) -> None:
        with self._lock:
            if self.model is not None:
                return
            if self._failed:
                raise RuntimeError(self._failed)
            try:
                import torch
                from transformers import AutoModelForCausalLM, AutoTokenizer
                try:
                    from transformers.utils import logging as hf_logging
                    hf_logging.set_verbosity_error()
                except Exception:
                    pass
                torch.set_num_threads(2)
                try:
                    torch.set_num_interop_threads(1)
                except RuntimeError:
                    pass
                print("LOCAL_LLM : loading TinyLlama confirmation classifier ...", flush=True)
                tok = AutoTokenizer.from_pretrained(self.cfg.local_model_id)
                requested_device = self.cfg.local_llm_device
                if requested_device == "auto":
                    requested_device = "cuda" if torch.cuda.is_available() else "cpu"
                use_cuda = requested_device == "cuda" and torch.cuda.is_available()
                if requested_device == "cuda" and not use_cuda:
                    raise RuntimeError("LOCAL_LLM_DEVICE=cuda but CUDA is unavailable")
                if requested_device == "cuda":
                    # is_available() alone does not prove the wheel has working kernels for this GPU.
                    try:
                        major, minor = torch.cuda.get_device_capability(0)
                        probe = torch.randn((256, 256), device="cuda", dtype=torch.float16)
                        _ = probe @ probe
                        torch.cuda.synchronize()
                        del probe
                    except Exception as gpu_exc:
                        if self.cfg.local_llm_require_cuda:
                            raise RuntimeError(f"PyTorch CUDA smoke test failed: {gpu_exc}") from gpu_exc
                        print(f"LOCAL_LLM : CUDA smoke test failed ({gpu_exc}); falling back to CPU", flush=True)
                        use_cuda = False
                if self.cfg.local_llm_require_cuda and not use_cuda:
                    raise RuntimeError("LOCAL_LLM_REQUIRE_CUDA=true but PyTorch CUDA is not usable")
                device = "cuda" if use_cuda else "cpu"
                dtype = torch.float16 if use_cuda else "auto"    # keep the checkpoint's own dtype on CPU
                print("LOCAL_LLM : using " + (f"GPU ({torch.cuda.get_device_name(0)})" if use_cuda else "CPU"), flush=True)
                try:
                    model = AutoModelForCausalLM.from_pretrained(self.cfg.local_model_id, dtype=dtype, low_cpu_mem_usage=True)
                except TypeError:
                    model = AutoModelForCausalLM.from_pretrained(self.cfg.local_model_id, torch_dtype=dtype, low_cpu_mem_usage=True)
                model.to(device)
                model.eval()
                model.generation_config.max_length = None
                try:                                         # first generate() is slow (kernel start-up): do it once now
                    warm = tok("Hello", return_tensors="pt").to(device)
                    with torch.inference_mode():
                        model.generate(**warm, max_new_tokens=4, do_sample=False, pad_token_id=tok.eos_token_id)
                    if use_cuda:
                        torch.cuda.synchronize()
                except Exception as warm_exc:
                    print(f"LOCAL_LLM : warm-up skipped ({str(warm_exc)[:80]})", flush=True)
                self.torch, self.tokenizer, self.model = torch, tok, model
                self._ready.set()
                print("LOCAL_LLM : TinyLlama confirmation classifier ready", flush=True)
            except Exception as exc:
                self._failed = f"could not load the local model ({exc})"
                raise RuntimeError(self._failed)

    def load_in_background(self) -> None:
        def run() -> None:
            try:
                self.load()
            except Exception as exc:
                print(f"LOCAL_LLM : unavailable - {str(exc)[:160]}.  Keyword rules only.", flush=True)
        if self.cfg.local_llm_on:
            threading.Thread(target=run, daemon=True, name="nia-tinyllama").start()
        else:
            print("LOCAL_LLM : disabled (LOCAL_LLM_ENABLED=false) - keyword rules only.", flush=True)

    def ready(self) -> bool:
        return self._ready.is_set()

    def _generate(self, messages: list, max_new: int, max_time: float) -> str:
        tok = self.tokenizer
        prompt = tok.apply_chat_template(messages, tokenize=False, add_generation_prompt=True)
        inputs = tok(prompt, return_tensors="pt").to(self.model.device)
        with self._gen, self.torch.inference_mode():
            out = self.model.generate(**inputs, max_new_tokens=max_new, max_time=max_time, do_sample=False,
                                      temperature=None, top_p=None, pad_token_id=tok.eos_token_id, eos_token_id=tok.eos_token_id)
        return tok.decode(out[0, inputs["input_ids"].shape[-1]:], skip_special_tokens=True).strip()

    def confirm(self, text: str, question: str, kitchen: bool) -> str | None:
        """'YES' / 'NO' / None (not ready, too slow, or UNCLEAR).  Only ever called after the keyword rules gave up."""
        if not self.ready():
            return None
        msgs = [{"role": "system", "content": self._SYSTEM}]
        for asked, said, label in self._SHOTS:
            msgs += [{"role": "user", "content": f'Robot asked: "{asked}"\nPerson answered: "{said}"'},
                     {"role": "assistant", "content": label}]
        msgs.append({"role": "user", "content": f'Robot asked: "{question[:200]}"\nPerson answered: "{text[:200]}"'})
        print("LOCAL_LLM : analysing confirmation ...", flush=True)
        try:
            out = self._generate(msgs, 5, self.cfg.llm_time)
        except Exception as exc:
            print(f"LOCAL_LLM : analysis failed ({str(exc)[:80]})", flush=True)
            return None
        m = re.search(r"\b(YES|NO|UNCLEAR)\b", out.upper())
        label = m.group(1) if m else "UNCLEAR"
        print(f"LOCAL_LLM : label={label}", flush=True)
        if label == "YES" and len(text.split()) < 2:         # a single unclear sound never sends the robot away
            return None
        return label if label in (I.YES, I.NO) else None


