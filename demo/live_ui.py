"""Live operator console for Reachy Mini: play moves before / after the collision filter.

    python -m demo.live_ui [--url http://<robot-ip>:8000] [--port 7860] [--advanced]

The default page plays the original, Target clearance, Predictive clearance (default), or Whole-move
optimisation (when demo/s0/<move>.optimized.json exists), with before/after comparisons at 1x. Limit
sweeps (demo/sweeps.py) are filtered only, at 1x or 0.5x; --advanced gives every control.

Served on localhost only. Pressing Play moves the robot; see docs/live_ui.md.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import gradio as gr
import pandas as pd

from demo.live_core import (BACK_OFF_MM, DEFAULT_ABORT_MM, DEFAULT_MARGIN, DEFAULT_URL, GEOMETRIES, LABELS,
                            PREDICTIVE_CLEARANCE, RISKY, SHAPES, TARGET_CLEARANCE, TYPICAL, WHOLE_MOVE_OPTIMISATION,
                            Controller, Settings, checker_verdicts, say)

CSS = """
#stop-btn {min-height: 110px; font-size: 2.2em; font-weight: 800;}
#play-btn {min-height: 60px; font-size: 1.3em;}
.big-btn {min-height: 90px; font-size: 1.5em;}
"""
# Escape anywhere on the page presses STOP.
JS = """
() => {
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') {
      const b = document.querySelector('#stop-btn');
      if (b) { b.click(); }
    }
  });
}
"""
SPEED_CHOICES = [("0.25×", 0.25), ("0.5×", 0.5), ("1×", 1.0)]


def move_choices(names, verdicts, hits):
    out = []
    for name in names:
        verdict, mm, margin = verdicts.get(name, ("?", math.nan, math.nan))
        label = f"{name}: {verdict}" + ("" if math.isnan(mm) else f" ({mm:.1f} mm, margin {margin:g})")
        if name in hits:
            label += " · contact seen"
        out.append((label, name))
    return out


def plot_frame(run):
    cols = {"t": [], "mm": [], "series": []}

    def add(xs, ys, series):
        cols["t"].extend(xs)
        cols["mm"].extend(ys)
        cols["series"].extend([series] * len(xs))

    if run is None:
        return pd.DataFrame(cols)
    add(*run.planned, "planned (sent)")
    if run.requested[0]:
        add(*run.requested, "original request")
    if run.measured_t:
        zero = run.stream_start if run.stream_start is not None else run.measured_t[-1]
        pts = [(t - zero, mm) for t, mm in zip(run.measured_t, run.measured_mm) if t - zero >= -3]
        if pts:
            add([p[0] for p in pts], [p[1] for p in pts], "measured")
    xs = cols["t"] or [0.0]
    lo, hi = min(xs + [0.0]), max(xs + [1.0])
    s = run.settings
    add([lo, hi], [s.margin_mm] * 2, "margin")
    add([lo, hi], [s.abort_mm] * 2, "abort (monitor only)" if s.monitor_only else "abort")
    return pd.DataFrame(cols)


def fmt(x, unit=" mm"):
    return "–" if x is None else f"{x:.1f}{unit}"


def status_text(c: Controller):
    run = c.run
    if run is None:
        return f"**Idle.** Robot: `{c.url}`. Nothing has been sent."
    s = run.settings
    mode = f"filter ON ({s.geometry}, {s.margin_mm:g} mm)" if s.filter_on else "filter OFF (original targets)"
    guard = "monitor only, no abort" if s.monitor_only else f"abort below {s.abort_mm:g} mm measured"
    what = {"play": s.move, "neutral": "return to neutral", "back_off": "back off from contact"}[run.kind]
    if run.kind != "play":
        mode = f"{s.geometry} clearance"
    if run.relative_floor_mm is not None and not s.monitor_only:
        guard = f"abort below {min(s.abort_mm, run.relative_floor_mm):.1f} mm measured (start - 1 mm)"
    lines = [f"**{run.kind}: {what}**, {mode}, {s.speed:g}×, {guard}",
             f"Phase: **{run.phase}**"]
    if run.total_ticks:
        lines.append(f"Tick {run.tick} / {run.total_ticks - 1}")
    if run.measured_mm:
        lines.append(f"Latest measured clearance: {run.measured_mm[-1]:.1f} mm")
    p = run.plan_info
    if p:
        filt = (f"{p['backend']}, {p['filter_s'] * 1e3:.0f} ms, {p['modified']}/{p['frames']} ticks modified"
                if s.filter_on else "off")
        plan = "none (filter off)" if p["plan_threshold_mm"] is None else f"{p['plan_threshold_mm']:.1f} mm"
        lines.append(f"Filter: {filt}. Planned-path threshold: {plan}; entry: {p['entry_threshold_mm']:.1f} mm")
    lines.append(f"Log: `{c._rel(run.log_path)}`")
    return "  \n".join(lines)


def summary_text(run):
    if run is None or not run.done:
        return ""
    m = run.summary
    head = "**ABORTED**" if run.aborted else "**Completed**"
    lines = [f"{head}" + (f": {run.reason}" if run.aborted else ""),
             f"Min measured clearance: {fmt(m.get('min_measured_mm'))} "
             f"(during playback {fmt(m.get('min_measured_playback_mm'))}); min planned {fmt(m.get('min_planned_mm'))}"]
    if run.kind == "play":
        lines.append(f"Ticks sent {m.get('ticks_sent')}/{m.get('ticks_total')}; modified by the filter: "
                     f"{m.get('ticks_modified') if run.settings.filter_on else 'n/a (filter off)'}")
    if run.recovery:
        lines.append(f"Recovery: {run.recovery}")
    if run.held_mm is not None:
        lines.append(f"Hold stored at {run.held_mm:.1f} mm clearance")
    if run.back_off_offered:
        lines.append(f"**The hold keeps the head in or near contact: press 'Back off' "
                     f"({BACK_OFF_MM:g} mm along the shell normal, checked, slow), then 'Return to neutral'.**")
    if run.labels:
        lines.append(f"Labelled: {', '.join(run.labels)}")
    return "  \n".join(lines)


def build(c: Controller, verdicts: dict):
    def settings(move, filter_on, geometry, margin, abort_mm, monitor_only, speed, accept):
        return Settings(move or "", bool(filter_on), geometry, float(margin), float(abort_mm), bool(monitor_only),
                        float(speed), bool(accept))

    with gr.Blocks(title="Reachy Mini live collision console") as demo:
        gr.Markdown(f"# Reachy Mini: live collision console\nRobot `{c.url}`. **Play moves the robot.** "
                    "STOP (or Escape) cancels and holds the measured pose. "
                    "Independent stop: `python -m robot.stop_now --execute --url <robot>`.")
        move = gr.State("")
        with gr.Row():
            with gr.Column(scale=2):
                hits = c.known_hits()
                risky = gr.Radio(move_choices(RISKY, verdicts["pollen-coarse"], hits), label="Risky moves")
                typical = gr.Radio(move_choices(TYPICAL, verdicts["pollen-coarse"], hits), label="Typical moves")
                gr.Markdown("Verdicts: offline checker on the original targets (plain move, checker margin, "
                            "retract poses allowed), for the selected geometry.")
            with gr.Column(scale=2):
                filter_on = gr.Checkbox(True, label="Filter ON")
                geometry = gr.Radio(list(GEOMETRIES), value="pollen-coarse", label="Geometry")
                margin = gr.Slider(0, 12, value=DEFAULT_MARGIN["pollen-coarse"], step=0.5, label="Filter margin (mm)")
                abort_mm = gr.Slider(0, 10, value=DEFAULT_ABORT_MM, step=0.5,
                                     label="Measured-pose abort threshold (mm), applied live")
                monitor_only = gr.Checkbox(False, label="Monitor only, don't abort (applied live)")
                speed = gr.Radio(SPEED_CHOICES, value=0.25, label="Speed")
                accept = gr.Checkbox(False, label="I accept a possible contact")
                gate = gr.Markdown()
                with gr.Row():
                    play = gr.Button("Play", variant="primary", elem_id="play-btn", interactive=False)
                    neutral = gr.Button("Return to neutral (checked, slow)")
                with gr.Row():
                    back_off = gr.Button("Back off from contact (checked, slow)")
                    back_off_mm = gr.Number(BACK_OFF_MM, minimum=0.5, maximum=10, step=0.5,
                                            label="Back-off distance (mm)")
                stop = gr.Button("STOP", variant="stop", elem_id="stop-btn")
                message = gr.Markdown()
        status = gr.Markdown(status_text(c))
        plot = gr.LinePlot(plot_frame(None), x="t", y="mm", color="series", x_title="playback time (s)",
                           y_title="clearance (mm)", height=380, label="Clearance: planned vs measured")
        summary = gr.Markdown()
        with gr.Row():
            label_buttons = [gr.Button(name, interactive=False) for name in LABELS]
        note = gr.Textbox(label="Note (optional, saved with the label)")
        label_msg = gr.Markdown()

        controls = [move, filter_on, geometry, margin, abort_mm, monitor_only, speed, accept]

        def pick(value):
            return value or "", gr.update(value=None)

        risky.input(pick, risky, [move, typical])
        typical.input(pick, typical, [move, risky])

        def on_geometry(g):
            h = c.known_hits()
            return (gr.update(value=DEFAULT_MARGIN[g]), gr.update(choices=move_choices(RISKY, verdicts[g], h)),
                    gr.update(choices=move_choices(TYPICAL, verdicts[g], h)))

        geometry.input(on_geometry, geometry, [margin, risky, typical])

        def on_abort(a, mo):
            if c.busy:
                c.set_abort(a, mo)
                return f"Abort threshold now {'monitor only' if mo else f'{a:g} mm'} on the running operation."
            return ""

        abort_mm.release(on_abort, [abort_mm, monitor_only], message)
        monitor_only.input(on_abort, [abort_mm, monitor_only], message)

        def on_play(*values):
            try:
                c.start(settings(*values))
                return "Play started."
            except Exception as e:
                return f"**Refused:** {e}"

        def on_neutral(*values):
            try:
                c.return_to_neutral(settings(*values))
                return "Returning to neutral."
            except Exception as e:
                return f"**Refused:** {e}"

        def on_back_off(*values):
            try:
                c.back_off(settings(*values[:-1]), float(values[-1]))
                return f"Backing off {float(values[-1]):g} mm along the contact normal."
            except Exception as e:
                return f"**Refused:** {e}"

        back_off.click(on_back_off, controls + [back_off_mm], message)
        play.click(on_play, controls, message)
        neutral.click(on_neutral, controls, message)
        stop.click(lambda: f"**{c.stop()}**", None, message, queue=False)

        def refresh(*values):
            s = settings(*values)
            reason = c.gate(s)
            can_label = c.last_play is not None and c.last_play.done and not c.busy
            return ([status_text(c), plot_frame(c.run), summary_text(c.run),
                     gr.update(interactive=reason is None), "" if reason is None else f"Play disabled: {reason}"]
                    + [gr.update(interactive=can_label)] * len(LABELS))

        timer = gr.Timer(0.25)
        outputs = [status, plot, summary, play, gate] + label_buttons
        timer.tick(refresh, controls, outputs, show_progress="hidden")
        for comp in (filter_on, accept, risky, typical):
            comp.change(refresh, controls, outputs, show_progress="hidden")

        for button, name in zip(label_buttons, LABELS):
            def on_label(text, name=name):
                try:
                    c.label(c.last_play, name, text or "")
                    return f"Saved '{name}' for {c.last_play.settings.move} to `{c._rel(c.labels_path)}` and the run log.", ""
                except Exception as e:
                    return f"**Not saved:** {e}", text
            button.click(on_label, note, [label_msg, note])
    return demo


def simple_status(c: Controller):
    run = c.run
    done, total = c.precomputed
    cache = "" if done >= total else f" (preparing moves {done}/{total}; {PREDICTIVE_CLEARANCE} first)"
    if run is None or (run.done and not c.busy):
        return f"Ready.{cache}"
    st = run.settings
    tick = f", tick {run.tick}/{run.total_ticks - 1}" if run.stream_start is not None else ""
    speed = "" if st.speed == 1.0 else f" {st.speed:g}×"
    segment = ""
    if run.sweep is not None and run.stream_start is not None and run.segment >= 0 and run.phase == "playing":
        segment = f" · **{run.sweep.segments[run.segment].label}**"
    return f"{st.move} · {st.playback_label}{speed}: {run.phase}{tick}{segment}{cache}"


SWEEP_SPEED_CHOICES = [("1×", 1.0), ("0.5×", 0.5)]


def build_simple(c: Controller, sweep_names=()):
    choices = RISKY + TYPICAL
    with gr.Blocks(title="Reachy Mini: before / after the filter") as demo:
        gr.Markdown(f"### Reachy Mini: before / after the collision filter\nRobot `{c.url}`, 1×. "
                    f"**{TARGET_CLEARANCE}** checks commanded head poses (pollen-coarse, 8 mm). "
                    f"**{PREDICTIVE_CLEARANCE}** also predicts motion from motor lag and checks the head and rods. "
                    f"**{WHOLE_MOVE_OPTIMISATION}** adjusts the entire move offline for head clearance.\n\n"
                    "**The buttons move the robot.** STOP or Escape: cancel and hold.")
        move = gr.Dropdown(choices, value=choices[0], label="Move")
        with gr.Row():
            original = gr.Button("Original", variant="secondary", elem_classes="big-btn")
            filtered = gr.Button(PREDICTIVE_CLEARANCE, variant="primary", elem_classes="big-btn")
            both = gr.Button(f"Original → {PREDICTIVE_CLEARANCE}", variant="primary", elem_classes="big-btn")
        with gr.Row():
            filtered_v1 = gr.Button(TARGET_CLEARANCE, variant="secondary", elem_classes="big-btn")
            both_v1 = gr.Button(f"Original → {TARGET_CLEARANCE}", variant="secondary", elem_classes="big-btn")
        # Shown only when demo/s0/<move>.optimized.json exists (offline whole-move optimisation).
        has_opt = c.has_optimized(choices[0])
        with gr.Row():
            optimized = gr.Button(WHOLE_MOVE_OPTIMISATION, variant="primary", elem_classes="big-btn", visible=has_opt)
            both_opt = gr.Button(f"Original → {WHOLE_MOVE_OPTIMISATION}", variant="primary", elem_classes="big-btn",
                                 visible=has_opt)
        sweep_titles = [(f"{n}: {c.sweep(n).title} ({c.sweep(n).move.t[-1]:.0f} s)", n) for n in sweep_names]
        with gr.Group(visible=bool(sweep_titles)):
            gr.Markdown("**Limit sweeps**: slow moves requested beyond the shell and played through the filter, "
                        "so that the output rides along the limit (head and rods). Filtered only: the "
                        "originals would hit the shell by design. The status line names the segment playing.")
            sweep = gr.Dropdown(sweep_titles, value=sweep_titles[0][1] if sweep_titles else None,
                                label="Limit sweep")
            sweep_speed = gr.Radio(SWEEP_SPEED_CHOICES, value=1.0, label="Sweep speed")
            with gr.Row():
                sweep_v2 = gr.Button(f"Sweep: {PREDICTIVE_CLEARANCE}", variant="primary", elem_classes="big-btn")
                sweep_v1 = gr.Button(f"Sweep: {TARGET_CLEARANCE}", variant="secondary", elem_classes="big-btn")
        stop = gr.Button("STOP", variant="stop", elem_id="stop-btn")
        status = gr.Markdown(simple_status(c))
        result = gr.Markdown()

        def go(mode):
            def handler(name):
                try:
                    c.simple_start(name, mode)
                    return simple_status(c)
                except Exception as e:
                    return f"Refused: {e}"
            return handler

        def go_sweep(mode):
            def handler(name, speed):
                try:
                    c.simple_start(name, mode, float(speed))
                    return simple_status(c)
                except Exception as e:
                    return f"Refused: {e}"
            return handler

        sweep_v2.click(go_sweep("filtered"), [sweep, sweep_speed], status, queue=False)
        sweep_v1.click(go_sweep("filtered_v1"), [sweep, sweep_speed], status, queue=False)
        original.click(go("original"), move, status, queue=False)
        filtered.click(go("filtered"), move, status, queue=False)
        both.click(go("both"), move, status, queue=False)
        filtered_v1.click(go("filtered_v1"), move, status, queue=False)
        both_v1.click(go("both_v1"), move, status, queue=False)
        optimized.click(go("optimized"), move, status, queue=False)
        both_opt.click(go("both_optimized"), move, status, queue=False)

        def on_move(name):
            shown = c.has_optimized(name)
            return gr.update(visible=shown), gr.update(visible=shown)

        move.change(on_move, move, [optimized, both_opt], queue=False)
        stop.click(lambda: f"**{c.stop()}**", None, status, queue=False)
        timer = gr.Timer(0.5)
        timer.tick(lambda: (simple_status(c), c.simple_result), None, [status, result], show_progress="hidden",
                   queue=False)
    return demo


def build_compare(c: Controller):
    """--compare: the original and SafeShell's filter on its own shape and on Pollen's fine meshes."""
    with gr.Blocks(title="Reachy Mini: shell shapes") as demo:
        gr.Markdown(f"### SafeShell shape or Pollen fine meshes\nRobot `{c.url}`. **The buttons move the robot.** "
                    "STOP or Escape: cancel and hold.")
        move = gr.Dropdown(RISKY + TYPICAL, value="helpful1", label="Move")
        with gr.Row():
            buttons = [(gr.Button(label, variant=v, elem_classes="big-btn"), mode) for label, mode, v in (
                ("Original", "original", "secondary"), (SHAPES["rim60"], "rim60", "primary"),
                (SHAPES["pollen-fine"], "pollen-fine", "primary"), ("One after the other", "both_shapes", "primary"))]
        stop = gr.Button("STOP", variant="stop", elem_id="stop-btn")
        status = gr.Markdown(simple_status(c))
        result = gr.Markdown()

        def go(mode):
            def handler(name):
                try:
                    c.simple_start(name, mode)
                    return simple_status(c)
                except Exception as e:
                    return f"Refused: {e}"
            return handler

        for button, mode in buttons:
            button.click(go(mode), move, status, queue=False)
        stop.click(lambda: f"**{c.stop()}**", None, status, queue=False)
        gr.Timer(0.5).tick(lambda: (simple_status(c), c.simple_result), None, [status, result],
                           show_progress="hidden", queue=False)
    return demo


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default=DEFAULT_URL, help=f"daemon origin (default {DEFAULT_URL})")
    ap.add_argument("--port", type=int, default=7860)
    ap.add_argument("--python-filter", action="store_true", help="use the Python filter even if the native one imports")
    ap.add_argument("--say", action="store_true", help="announce runs aloud on the Mac (off by default)")
    ap.add_argument("--advanced", action="store_true",
                    help="full page: geometry, margin, thresholds, speed, plot, labels, recovery")
    ap.add_argument("--compare", action="store_true",
                    help="SafeShell's filter on its own shell shape and on Pollen's fine meshes")
    args = ap.parse_args()
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    c = Controller(args.url, use_native=not args.python_filter, announce=say if args.say else (lambda _: None))
    if args.advanced:
        print("Computing offline checker verdicts...", flush=True)
        verdicts = {g: checker_verdicts(RISKY + TYPICAL, g) for g in GEOMETRIES}
        page = build(c, verdicts)
    elif args.compare:
        c.refuse_app = True
        page = build_compare(c)
    else:
        from demo.sweeps import NAMES as SWEEPS

        c.precompute(RISKY + TYPICAL, sweeps=SWEEPS)  # background; the page does not wait for it
        page = build_simple(c, SWEEPS)
    page.launch(server_name="127.0.0.1", server_port=args.port, css=CSS, js=JS)


if __name__ == "__main__":
    main()
