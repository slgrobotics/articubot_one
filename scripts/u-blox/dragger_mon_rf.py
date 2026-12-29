"""
Created by OpenAI GPT-6 (Codex) on 2026-12-29. This code was generated
by AI and likely has not been reviewed by a human.

Check RF interference, satellite signals, fixes and corrections on both Dragger F9Ps.

Stop the GPS drivers and free the USB ports before running. This read-only tool
verifies receiver USB serial identities and changes no receiver settings.
Run from the workspace root:

    sudo src/articubot_one/scripts/u-blox/dragger_usb_rebind.sh
    python3 -u src/articubot_one/scripts/u-blox/dragger_mon_rf.py

Stage 1 polls MON-RF and SEC-SIG for 60 seconds. Stage 2 polls NAV-PVT and
NAV-SAT for another 60 seconds. USB timeouts can extend either stage slightly.
Drivers remain stopped, so correction streams normally supplied by those
drivers will also stop. Missing corrections in this test can reflect that.

RF tables show sample counts and min/median/max. noisePerMS is receiver noise
in raw units, AGC is raw gain counts normalized to 0..100%, and CW is the
0..255 continuous-wave interference indicator. Compare with the same receiver's
baseline. MON-RF flags 0 mean unknown/disabled/unavailable, not clear.
SEC-SIG reports jamming only; this tool does not assess spoofing.

Navigation tables count distinct receiver epochs, avoiding duplicate polls.
Fix type, fix-valid flag, differential-use flag and RTK carrier state are
reported separately. Accuracy is the receiver's estimate in meters.
Correction age is a receiver-reported range, not an exact age; unavailable
can also mean unsupported firmware. It does not identify the correction source.
NAV-SAT C/N0 is in dB-Hz, with zero excluded from signal statistics. It is a
satellite-level report, not a separate L1/L2 signal analysis. The per-satellite
table includes used-in-navigation and correction-available sample counts.
C/N0 below 30 and at least 40 are descriptive bins, not pass/fail limits.
The final digest reports observed warnings, fix availability and correction
freshness without assuming both receivers have the same RTK role.

Protocol reference (F9 HPG 1.50, NAV-PVT and NAV-SAT):
https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.50_InterfaceDescription_UBXDOC-963802114-12815.pdf
"""
from collections import Counter, defaultdict
from contextlib import ExitStack
from statistics import median
import struct
import time

from dragger_usb_serial import DEVICES, Nak, descriptor, exchange, port


def decode(data):
    if len(data) < 4 or data[0] != 0 or len(data) != 4 + 24 * data[1]:
        raise ValueError("Unexpected MON-RF version or length")
    for offset in range(4, len(data), 24):
        noise, gain, cw = struct.unpack_from("<HHB", data, offset + 12)
        yield data[offset], (noise, 100 * gain / 8191, cw), data[offset + 1] & 3


def security(data):
    if len(data) < 4 or data[0] != 2 or len(data) != 4 + 4 * data[3]:
        return "unknown format"
    if not data[1] & 1:
        return "disabled"
    return ("unknown", "clear", "warning", "critical")[(data[1] >> 1) & 3]


AGE_RANGES = (
    "unavailable", "0–1 s", "1–2 s", "2–5 s", "5–10 s", "10–15 s",
    "15–20 s", "20–30 s", "30–45 s", "45–60 s", "60–90 s",
    "90–120 s", ">=120 s", ">=120 s", ">=120 s", ">=120 s",
)
FIX_TYPES = {0: "no fix", 1: "dead reckoning", 2: "2D", 3: "3D",
             4: "GNSS + dead reckoning", 5: "time only"}
GNSS = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou",
        4: "IMES", 5: "QZSS", 6: "GLONASS", 7: "NavIC"}


def navigation(data):
    if len(data) != 92:
        raise ValueError("Unexpected NAV-PVT length")
    flags = data[21]
    return dict(
        epoch=struct.unpack_from("<I", data)[0],
        fix=FIX_TYPES.get(data[20], f"unknown({data[20]})"),
        valid=bool(flags & 1), differential=bool(flags & 2),
        carrier=("none", "float", "fixed", "reserved")[flags >> 6],
        satellites=data[23],
        hacc=struct.unpack_from("<I", data, 40)[0] / 1000,
        vacc=struct.unpack_from("<I", data, 44)[0] / 1000,
        age=(struct.unpack_from("<H", data, 78)[0] >> 1) & 15,
    )


def satellites(data):
    if len(data) < 8 or data[4] != 1 or len(data) != 8 + 12 * data[5]:
        raise ValueError("Unexpected NAV-SAT version or length")
    rows = []
    for offset in range(8, len(data), 12):
        flags = struct.unpack_from("<I", data, offset + 8)[0]
        rows.append((data[offset], data[offset + 1], data[offset + 2],
                     bool(flags & 8), bool(flags & 64)))
    return struct.unpack_from("<I", data)[0], rows


def stats(values):
    return (f"{min(values):.1f}/{median(values):.1f}/{max(values):.1f}"
            if values else "unavailable")


def navigation_stage(ports):
    fixes = defaultdict(list)
    signals = defaultdict(list)
    per_satellite = defaultdict(list)
    seen = defaultdict(set)
    errors = defaultdict(Counter)
    print("\nStage 2: polling NAV-PVT and NAV-SAT for 60 seconds", flush=True)
    started = time.monotonic()
    deadline = started + 60
    cycle = 0
    while time.monotonic() < deadline:
        for path, fd in ports.items():
            for name, message, decoder in (
                ("NAV-PVT", b"\x01\x07", navigation),
                ("NAV-SAT", b"\x01\x35", satellites),
            ):
                try:
                    result = decoder(exchange(fd, message))
                except (TimeoutError, Nak, ValueError) as error:
                    errors[path][name + ": " + str(error)] += 1
                    continue
                epoch = result["epoch"] if name == "NAV-PVT" else result[0]
                if epoch in seen[path, name]:
                    continue
                seen[path, name].add(epoch)
                if name == "NAV-PVT":
                    fixes[path].append(result)
                else:
                    signals[path].append(result[1])
                    for gnss, sv, cno, used, corrected in result[1]:
                        per_satellite[path, gnss, sv].append((cno, used, corrected))
        cycle += 1
        time.sleep(max(0, min(deadline, started + cycle) - time.monotonic()))

    complete = True
    for path in ports:
        rows = fixes[path]
        epochs = signals[path]
        print(f"\n{path}: {len(rows)} distinct PVT epochs, {len(epochs)} SAT epochs")
        print("  Poll errors:", dict(errors[path]))
        for key in ("fix", "valid", "differential", "carrier"):
            print(f"  {key} sample counts:", dict(Counter(row[key] for row in rows)))
        print("  Correction age sample counts:",
              dict(Counter(AGE_RANGES[row["age"]] for row in rows)))
        for key in ("satellites", "hacc", "vacc"):
            print(f"  {key} min/median/max:", stats([row[key] for row in rows]))
        cnos = [sat[2] for epoch in epochs for sat in epoch if sat[2] > 0]
        print("  All nonzero satellite C/N0 min/median/max (dB-Hz):", stats(cnos))
        print("  Nonzero C/N0 samples below 30 / at least 40 dB-Hz:",
              sum(c < 30 for c in cnos), "/", sum(c >= 40 for c in cnos))
        print("  Satellite, samples, C/N0 min/median/max dB-Hz, used, corrections available")
        for (device, gnss, sv), samples in sorted(per_satellite.items()):
            if device == path:
                print(f"    {GNSS.get(gnss, str(gnss))}-{sv:02d}", len(samples),
                      stats([c for c, _, _ in samples if c > 0]),
                      sum(u for _, u, _ in samples), sum(d for _, _, d in samples))
        print("  Digest:")
        if rows:
            valid = sum(row["valid"] for row in rows)
            fixed = sum(row["valid"] and row["carrier"] == "fixed" for row in rows)
            stale = sum(row["age"] >= 4 for row in rows)
            unknown = sum(row["age"] == 0 for row in rows)
            print(f"    Valid navigation fixes in {valid}/{len(rows)} epochs; "
                  f"valid RTK fixed in {fixed}/{len(rows)}.")
            print(f"    Correction age >=5 seconds in {stale}/{len(rows)} epochs; "
                  f"age unavailable in {unknown}/{len(rows)}.")
            print("    RTK expectations depend on each receiver's configured role and "
                  "whether its correction feed is still running.")
        else:
            print("    No fix or correction-age assessment is available.")
        if cnos:
            print(f"    Median observed satellite C/N0 is {median(cnos):.1f} dB-Hz; "
                  "compare with an open-sky baseline on this receiver.")
        else:
            print("    No nonzero satellite signal levels were returned.")
        complete &= bool(rows and epochs)
    return complete


def main():
    samples = defaultdict(list)
    flags = defaultdict(Counter)
    states = defaultdict(Counter)
    unavailable = set()
    with ExitStack() as stack:
        ports = {}
        for path, serial in DEVICES.items():
            fd = stack.enter_context(port(path))
            if descriptor(fd) != serial:
                raise RuntimeError(f"Unexpected receiver on {path}")
            ports[path] = fd
        print("Receivers:", ", ".join(ports), flush=True)
        print("Stage 1: polling MON-RF and SEC-SIG for 60 seconds", flush=True)
        start = time.monotonic()
        for i in range(60):
            if time.monotonic() >= start + 60:
                break
            for path, fd in ports.items():
                try:
                    for block, values, flag in decode(exchange(fd, b"\x0a\x38")):
                        samples[path, block].append(values)
                        flags[path, block][flag] += 1
                except (TimeoutError, Nak, ValueError) as error:
                    print(path, "MON-RF", error)
                    continue
                if path not in unavailable:
                    try:
                        states[path][security(exchange(fd, b"\x27\x09"))] += 1
                    except (TimeoutError, Nak) as error:
                        print(path, "SEC-SIG unavailable", error)
                        unavailable.add(path)
            time.sleep(max(0, start + i + 1 - time.monotonic()))
        navigation_complete = navigation_stage(ports)
    print("\nStage 1 RF results")
    for path in DEVICES:
        print(path, "SEC-SIG", dict(states[path]))
        counts = states[path]
        warnings = counts["warning"] + counts["critical"]
        assessed = counts["clear"] + warnings
        print(f"  Jamming digest: {warnings} warning/critical samples out of "
              f"{assessed} assessed samples; "
              f"{sum(counts.values()) - assessed} unavailable/disabled/unknown.")
        if not assessed:
            print("  No usable jamming-state assessment was obtained.")
    print("RF block, samples, min/median/max for noisePerMS, AGC %, CW, raw flag counts")
    for key, rows in sorted(samples.items()):
        stats = [f"{min(v):.1f}/{median(v):.1f}/{max(v):.1f}" for v in zip(*rows)]
        print(*key, len(rows), *stats, dict(flags[key]))
    if not navigation_complete or any((path, band) not in samples for path in DEVICES for band in (0, 1)):
        raise SystemExit("Incomplete RF or navigation coverage; review errors above")


if __name__ == "__main__":
    main()
