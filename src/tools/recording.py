"""Look into a QuestLHSync recording, and pull out what replaying it needs.

python src/tools/recording.py SESSION.txt                 summary: records, bookmarks, driver and headset facts
python src/tools/recording.py SESSION.txt --extract DIR   ... and DIR/calibration.json, stations.json, state.json,
                                                          gravity.json, relations.json as the recording started

Then:  out/qlhs_replay.exe SESSION.txt --calib DIR/calibration.json --dir DIR --pings --learn
(DIR is the replay's state directory: it reads and writes stations.json and state.json there, never the live ones.)
Only DIR is written. The recording's format is in docs/recording.md.
"""
import argparse
import collections
import json
from pathlib import Path

FILES = {"calibration": "calibration.json", "stations.json": "stations.json", "state.json": "state.json",
         "gravity.json": "gravity.json", "relations.json": "relations.json"}


def inspect(path, out=None):
    kinds, diagnostics, meta, marks = collections.Counter(), collections.Counter(), {}, []
    first = last = None
    with Path(path).open(encoding="utf-8", errors="replace") as stream:
        for line in stream:
            try:
                stamp, kind, body = line.rstrip("\r\n").split(" ", 2)
                t = int(stamp) / 1e9
            except ValueError:
                continue  # a torn last line
            first = t if first is None else first
            last = t
            kinds[kind] += 1
            if kind == "D":
                diagnostics[body.split(" ", 1)[0]] += 1
            elif kind == "M":
                marks.append((t - first, json.loads(body)))
            elif kind == "J":
                key, _, value = body.partition(" ")
                if key not in meta or not meta[key]:  # the first non-empty one: the state the recording started from
                    meta[key] = json.loads(value)
    if first is None:
        raise SystemExit("no records")
    print(f"{path}: {last - first:.0f} s")
    print("records:", ", ".join(f"{k} {n}" for k, n in sorted(kinds.items())))
    print("diagnostics:", ", ".join(f"{k} {n}" for k, n in diagnostics.most_common()) or "none (an older recording)")
    for key in ("driver_version", "driver_settings", "headset", "headset_hello", "streamer"):
        if key in meta:
            print(f"{key}: {meta[key]}")
    for t, text in marks:
        print(f"bookmark {t:7.1f} s  {text}")
    if "calibration" not in meta or not meta["calibration"]:
        print("no embedded calibration: replaying needs --calib from the headset")
    if out:
        out = Path(out)
        out.mkdir(parents=True, exist_ok=True)
        for key, name in FILES.items():
            if meta.get(key):
                (out / name).write_text(meta[key], encoding="utf-8")
                print(f"wrote {out / name}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--extract", metavar="DIR")
    a = ap.parse_args()
    inspect(a.recording, a.extract)