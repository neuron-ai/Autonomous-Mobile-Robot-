"""intents.py - turns the words Whisper heard into something the robot steps can use.

Only four questions are asked here, and nothing else:
    parse_table()   which table number did the kitchen say?
    yes_no()        did the person say YES or NO?
    command()       STOP / CANCEL / RESUME while the robot is driving
    kitchen_relevant()  does this sound like the kitchen talking about an order?

Plain keyword rules, no model.  TinyLlama is only asked when yes_no() cannot decide (see nia.py).
"""
from __future__ import annotations

import re
from difflib import SequenceMatcher

YES, NO = "YES", "NO"

_DEV = str.maketrans("०१२३४५६७८९", "0123456789")


def norm(text: str) -> str:
    """'Table-4, please!' -> 'table 4 please'   (lower case, no punctuation, digits split from letters)"""
    t = (text or "").lower().replace("’", "'").translate(_DEV).replace("'", "")
    t = re.sub(r"(?<=[a-z])(?=\d)|(?<=\d)(?=[a-z])", " ", t)
    t = re.sub(r"[^a-z0-9\s\u0900-\u097f]", " ", t)
    return " ".join(t.split())


# --------------------------------------------------------------------------- speech-recognition repair
_W2N = {"zero": "0", "one": "1", "won": "1", "two": "2", "three": "3", "tree": "3", "four": "4",
        "five": "5", "six": "6", "seven": "7", "eight": "8", "ate": "8", "nine": "9", "ten": "10",
        "eleven": "11", "twelve": "12", "thirteen": "13", "fourteen": "14", "fifteen": "15",
        "sixteen": "16", "seventeen": "17", "eighteen": "18", "nineteen": "19", "twenty": "20"}


def fix_asr(text: str) -> str:
    """Repair common Whisper mistakes ('table for' -> 'table 4') without touching the word 'to' in 'deliver to table 4'."""
    t = (text or "").lower().strip()
    t = re.sub(r"\b(stable|cable|tabel|tablet)\b(?=\s+(?:number\s+)?\w+)", "table", t)
    t = re.sub(r"\b(lorded|lauded|loded|load it|loaded it)\b", "loaded", t)
    t = re.sub(r"\bthe liver\b", "deliver", t)
    t = re.sub(r"\bdelivered\s+to\b", "deliver to", t)
    for word, digit in (("to", "2"), ("too", "2"), ("for", "4"), ("fore", "4")):       # only at the very end of the sentence
        t = re.sub(rf"\b(table|number)\s+{word}([,.!?]*)$", rf"\1 {digit}\2", t)
    words = "|".join(sorted((w for w in _W2N), key=len, reverse=True))
    t = re.sub(rf"\b(table|number)\s+(?:number\s+)?({words})\b", lambda m: f"{m.group(1)} {_W2N[m.group(2)]}", t)
    return re.sub(r"\s+", " ", t).strip()


# --------------------------------------------------------------------------- table number
_NUM = {w: i for i, w in enumerate(
    "zero one two three four five six seven eight nine ten eleven twelve thirteen fourteen fifteen "
    "sixteen seventeen eighteen nineteen".split())}
_NUM.update({"ek": 1, "do": 2, "teen": 3, "char": 4, "chaar": 4, "paanch": 5, "panch": 5, "chhe": 6, "chhah": 6,
             "saat": 7, "aath": 8, "nau": 9, "das": 10, "एक": 1, "दो": 2, "तीन": 3, "चार": 4, "पांच": 5, "पाँच": 5,
             "छह": 6, "सात": 7, "आठ": 8, "नौ": 9, "दस": 10})
_TENS = {"twenty": 20, "thirty": 30}
_SOUNDS = {"to": 2, "too": 2, "for": 4, "fore": 4, "won": 1, "tree": 3, "free": 3, "ate": 8}   # Whisper mishearings
_TABLE = {"table", "tables", "tbl", "टेबल"}
_SKIP = {"number", "num", "no", "nr", "nambar", "is", "at", "on", "the"}                       # 'table number 4', 'table no 4'
_TAIL = {"please", "now", "thanks", "thank", "you", "sir", "madam", "ji", "pls", "ok", "okay", "confirm"}


def _is_table_word(t: str) -> bool:
    return t in _TABLE or (len(t) >= 4 and t[0] == "t" and SequenceMatcher(None, t, "table").ratio() >= 0.75)


def _num_at(toks: list[str], i: int) -> int | None:
    if i >= len(toks):
        return None
    t = toks[i]
    if t.isdigit() and len(t) <= 3:
        return int(t)
    if t in _TENS:
        unit = _NUM.get(toks[i + 1]) if i + 1 < len(toks) else None
        return _TENS[t] + (unit if unit and 1 <= unit <= 9 else 0)
    return _NUM.get(t)


def parse_table(text: str, bare_ok: bool = False) -> int | None:
    """'deliver to table 4' / 'table number two' / 'tray loaded, table 12' -> 4 / 2 / 12.
    bare_ok=True (Nia just asked 'which table?') also accepts a lone '2' or 'two'."""
    toks = norm(fix_asr(text)).split()
    for i, t in enumerate(toks):
        if not _is_table_word(t):
            continue
        j = i + 1
        while j < len(toks) and toks[j] in _SKIP:
            j += 1
        n = _num_at(toks, j)
        if n is not None:
            return n
        if j < len(toks) and toks[j] in _SOUNDS and all(x in _TAIL for x in toks[j + 1:]):
            return _SOUNDS[toks[j]]
    if bare_ok:
        core = [t for t in toks if t not in _TAIL and t not in _SKIP]
        if len(core) == 1 and core[0] in _SOUNDS:
            return _SOUNDS[core[0]]
        if core and (len(core) == 1 or (len(core) == 2 and core[0] in _TENS)):
            return _num_at(core, 0)
    return None


