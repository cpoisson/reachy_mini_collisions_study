# ruff: noqa
"""Compare two replay.py outputs (before = main 25a00d3, after = feat/44-slow-contact): per move, what changed.

    python compare.py before.json after.json > result.md
"""
import json
import sys

import numpy as np

b = json.load(open(sys.argv[1]))
a = json.load(open(sys.argv[2]))
names = list(a["moves"])
TOL = 0.01  # mm


def f(x, nd=1):
    return "-" if x is None else f"{x:.{nd}f}"


def changed(rb, ra):
    keys = ("out_gap_min", "shift_max", "head_rule_min", "rod_min")
    return any(abs(rb[k] - ra[k]) > TOL for k in keys) or rb["head_contacts"] != ra["head_contacts"] \
        or rb["rod_contacts"] != ra["rod_contacts"]


out = [f"# Library replay, before (main 25a00d3) and after (feat/44-slow-contact)", "",
       f"Machine: {a['meta']['machine']}. Live: causal settings, 50 Hz, max_queries 600, no tag, "
       "seeded on the move's first pose (unseeded where that pose is out of reach). Protect: FilterV2.run; before, "
       "with the move's name as tag (the list applied to waiting, mini-deep-sleep, toc-toc-toc). Predicted contacts: "
       "frames whose predicted head rule < 0 (head) or rod value below min(8, 0.1 (v - 20)) mm (rods), on the output.",
       ""]
q = [n for n in names if a["moves"][n]["protect"]["any_allowed"]]
out.append(f"Qualify as slow contact in protect: {', '.join(q)}.")
lq = [n for n in names if a["moves"][n]["live"]["any_allowed"]]
out.append(f"Allowed on some live tick: {', '.join(lq)}.")
out.append("")
for mode in ("protect", "live"):
    ch = [n for n in names if changed(b["moves"][n][mode], a["moves"][n][mode])]
    out.append(f"## {mode}: {len(ch)} of {len(names)} moves changed (min gap, max shift, predicted head/rod beyond {TOL} mm, or contact counts)")
    out.append("")
    out.append("| move | allowed frames | toggles | in band not allowed | min out gap b/a | max shift b/a | head contacts b/a "
               "(min rule) | rod contacts b/a (min) |")
    out.append("|---|---|---|---|---|---|---|---|")
    for n in ch:
        rb, ra = b["moves"][n][mode], a["moves"][n][mode]
        out.append(f"| {n} | {ra['allowed_frames']}/{ra['frames']} | {ra['toggles']} | {ra['band_not_allowed']} | "
                   f"{f(rb['out_gap_min'], 2)} / {f(ra['out_gap_min'], 2)} | {f(rb['shift_max'])} / {f(ra['shift_max'])} | "
                   f"{rb['head_contacts']} / {ra['head_contacts']} ({f(rb['head_rule_min'], 2)} / {f(ra['head_rule_min'], 2)}) | "
                   f"{rb['rod_contacts']} / {ra['rod_contacts']} ({f(rb['rod_min'], 2)} / {f(ra['rod_min'], 2)}) |")
    out.append("")
out.append("## The three resting moves, live, against main with their names as tags")
out.append("")
out.append("| move | variant | min out gap | max shift | head contacts | allowed frames |")
out.append("|---|---|---|---|---|---|")
for n in ("waiting", "mini-deep-sleep", "toc-toc-toc"):
    for lab, rr in (("main, tag, seeded", b["moves"][n]["live_tagged"]), ("main, tag, unseeded", b["moves"][n]["live_tagged_unseeded"]),
                    ("main, no tag, seeded", b["moves"][n]["live"]), ("after, seeded", a["moves"][n]["live"]),
                    ("after, unseeded", a["moves"][n]["live_unseeded"])):
        out.append(f"| {n} | {lab} | {f(rr['out_gap_min'], 2)} | {f(rr['shift_max'], 2)} | {rr['head_contacts']} | "
                   f"{rr['allowed_frames']}/{rr['frames']} |")
out.append("")
sp_a = json.load(open("speeds_after.json"))
sp_m = json.load(open("speeds_main_tagged.json"))
out.append("## Max closing speed [mm/s] over 60 ms while allowed, within 6 mm: output gap / predicted measured gap")
out.append("")
out.append("| move | protect | live seeded | live unseeded | main with tag: protect / live |")
out.append("|---|---|---|---|---|")
for n, r in sp_a.items():
    m = sp_m.get(n)
    out.append(f"| {n} | {f(r['protect'][0])} / {f(r['protect'][1])} | {f(r['live_seeded'][0])} / {f(r['live_seeded'][1])} | "
               f"{f(r['live_unseeded'][0])} / {f(r['live_unseeded'][1])} | "
               + (f"{f(m['protect'][0])} / {f(m['protect'][1])}; {f(m['live_seeded'][0])} / {f(m['live_seeded'][1])}" if m else "not listed")
               + " |")
out.append("")
seq_a = json.load(open("sequence_after.json"))
seq_m = json.load(open("sequence_main_tagged.json"))
out.append("## Live, no reset: a move, then waiting (seeded on the first move's first pose)")
out.append("")
out.append("| before waiting | after: waiting frames allowed, min / last output gap | main, waiting tagged |")
out.append("|---|---|---|")
for x, y in zip(seq_a, seq_m):
    out.append(f"| {x['before']} | {x['waiting_allowed']}/{x['waiting_frames']}, {x['waiting_min_gap']:.2f} / {x['waiting_last_gap']:.2f} | "
               f"{y['waiting_allowed']}/{y['waiting_frames']}, {y['waiting_min_gap']:.2f} / {y['waiting_last_gap']:.2f} |")
out.append("")
out.append("## Cost per tick on this Mac (Apple arm64, Rust cost_s), not the CM4")
out.append("")
out.append("Interleaved runs (main, branch, main, branch) on 14 moves, all ticks pooled; run 2 shown, run 1 within 5 %. "
           "Live: seeded, untagged, 50 Hz, max_queries 600. Protect: per-tick gate cost (shaping apart); main with tags.")
out.append("")
tm, ta = json.load(open("timing_main_2.json")), json.load(open("timing_after_2.json"))
out.append("| mode | build | p50 / p99 / max us | GJK queries p50 / p99 / max |")
out.append("|---|---|---|---|")
for mode in ("live", "protect"):
    for lab, d in (("main", tm), ("branch", ta)):
        r = d[mode]
        out.append(f"| {mode} | {lab} | {' / '.join(f'{x:.0f}' for x in r['us'])} | {' / '.join(f'{x:.0f}' for x in r['q'])} |")
out.append("")
out.append("| move | live main p50/p99/max us, max q | live branch | protect main | protect branch |")
out.append("|---|---|---|---|---|")
for n in tm["live"]["per"]:
    g = lambda d, mo: " / ".join(f"{x:.0f}" for x in d[mo]["per"][n][:3]) + f", {d[mo]['per'][n][3]:.0f} q"
    out.append(f"| {n} | {g(tm, 'live')} | {g(ta, 'live')} | {g(tm, 'protect')} | {g(ta, 'protect')} |")
out.append("")
out.append("## Every move (after): protect | live")
out.append("")
out.append("| move | P allowed | P min gap | P shift | P head/rod contacts | L allowed | L toggles | L min gap | L shift | L head/rod contacts | L vclose allowed |")
out.append("|---|---|---|---|---|---|---|---|---|---|---|")
for n in names:
    p, l = a["moves"][n]["protect"], a["moves"][n]["live"]
    out.append(f"| {n} | {p['allowed_frames']} | {f(p['out_gap_min'], 2)} | {f(p['shift_max'])} | {p['head_contacts']}/{p['rod_contacts']} | "
               f"{l['allowed_frames']} | {l['toggles']} | {f(l['out_gap_min'], 2)} | {f(l['shift_max'])} | "
               f"{l['head_contacts']}/{l['rod_contacts']} | {f(l['vclose_out_allowed'])} |")
print("\n".join(out))
