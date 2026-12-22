#!/usr/bin/env python3
"""
Builds sketch/stops_data.h from Wiener Linien Open Government Data (OGD) CSVs.
Generates one clean entry per (RBL, Line, Direction), filtering out depot/garage
pull-in patterns so every search result corresponds to a real regular line.

Data source: City of Vienna / Wiener Linien (CC BY 4.0)
  https://www.wienerlinien.at/ogd_realtime/doku/ogd/
"""
import csv
import gzip
import json
import os
import sys
from collections import defaultdict


def build_stops_header(csv_dir: str, out_path: str) -> None:
    stops = {}
    with open(os.path.join(csv_dir, "haltepunkte.csv"), encoding="utf-8-sig") as f:
        for r in csv.DictReader(f, delimiter=";"):
            stops[r["StopID"]] = r["StopText"].strip()

    lines = {}
    with open(os.path.join(csv_dir, "linien.csv"), encoding="utf-8-sig") as f:
        for r in csv.DictReader(f, delimiter=";"):
            if r.get("Realtime") == "1":
                lines[r["LineID"]] = (
                    r["LineText"].strip(),
                    int(r.get("SortingHelp") or 9999),
                )

    patterns = defaultdict(list)
    with open(os.path.join(csv_dir, "fahrwegverlaeufe.csv"), encoding="utf-8-sig") as f:
        for r in csv.DictReader(f, delimiter=";"):
            lid = r["LineID"]
            if lid not in lines:
                continue
            patterns[(lid, r["PatternID"], r["Direction"])].append(
                (int(r["StopSeqCount"]), r["StopID"])
            )

    by_ld = defaultdict(list)
    for (lid, pid, direction), seq in patterns.items():
        seq.sort()
        last_name = stops.get(seq[-1][1], "").lower()
        if any(k in last_name for k in ("abstellplatz", "betriebsbahnhof", "garage")):
            continue
        by_ld[(lid, direction)].append(seq)

    # Keep the longest non-depot pattern per (LineID, Direction) -> main regular route
    records_map = {}
    for (lid, direction), seqs in by_ld.items():
        main_seq = max(seqs, key=len)
        ltext, sort_h = lines[lid]
        term = stops.get(main_seq[-1][1], "")
        for idx, (_, sid) in enumerate(main_seq):
            if idx == len(main_seq) - 1:
                continue
            if sid not in stops:
                continue
            key = (int(sid), ltext)
            if key not in records_map:
                records_map[key] = (int(sid), stops[sid], ltext, term, sort_h)

    ordered = sorted(
        records_map.values(),
        key=lambda x: (x[1].lower(), x[4], x[2], x[0]),
    )
    records = [[r[0], r[1], r[2], r[3]] for r in ordered]

    raw = json.dumps(records, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    gz = gzip.compress(raw, compresslevel=9)

    with open(out_path, "w", encoding="utf-8") as out:
        out.write("// Auto-generated from Wiener Linien OGD CSVs (CC BY 4.0)\n")
        out.write(f"// {len(records)} (RBL, Line, Direction) entries | raw {len(raw)} B | gzip {len(gz)} B\n")
        out.write("#pragma once\n")
        out.write("#include <Arduino.h>\n\n")
        out.write(f"static const size_t kStopsJsonGzLen = {len(gz)};\n")
        out.write("static const uint8_t kStopsJsonGz[] PROGMEM = {\n")
        for i in range(0, len(gz), 16):
            chunk = ", ".join(f"0x{b:02x}" for b in gz[i : i + 16])
            comma = "," if i + 16 < len(gz) else ""
            out.write(f"  {chunk}{comma}\n")
        out.write("};\n")

    print(f"Wrote {out_path}: {len(records)} entries, {len(gz):,} bytes gzipped")


if __name__ == "__main__":
    build_stops_header(sys.argv[1], sys.argv[2])
