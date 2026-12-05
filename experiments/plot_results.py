"""Draw report and slide figures from the paired experiment outputs (headless).

Reads the CSV files written by experiments/metrics.py (summary.csv and
paired_differences.csv) and, for timelines, the run folders written by the
runners (pair-<id>/<policy>/run-*/manifest.json and events.jsonl). Writes PNG
files into the figures folder:

  results_by_scenario.png  one panel per metric, one dot per run (seed), policies side by side
  paired_differences.png   adaptive minus fixed_order for each pair, with the mean
  timeline_<pair_id>.png   what happened to each request in the two runs of one pair

Missing optional columns and empty metrics are skipped, not errors. Runs that
used different launch arguments (a "variant" column in summary.csv) stay apart.
Times are run-clock seconds after the robot became ready.

Usage:
  python3 -m experiments.plot_results --metrics experiments/results \\
      --outputs experiments/outputs --figures experiments/results/figures
"""
import argparse
import csv
import json
import math
import re
from pathlib import Path
from statistics import mean

HERE = Path(__file__).resolve().parent
POLICIES = ("fixed_order", "adaptive")
# One colour per policy in every figure (colour-blind safe).
COLOURS = {"fixed_order": "#D55E00", "adaptive": "#0072B2"}
# (summary.csv column, axis label with unit, scale applied for display).
METRICS = (
    ("last_delivery_seconds", "Last delivery (s)", 1),
    ("all_terminal_seconds", "All requests finished (s)", 1),
    ("urgent_mean_delay_seconds", "Urgent request delay (s)", 1),
    ("success_rate", "Requests delivered (%)", 100),
    ("mean_arrival_error_m", "Mean arrival error (m)", 1),
    ("postponements", "Postponements (count)", 1),
)
DIFFERENCE_LABELS = {
    "success_rate": "Delivered (percentage points)",
    "postponements": "Postponements (count)",
    "mean_arrival_error_m": "Mean arrival error (m)",
}
# Scenarios that get a timeline when no --timeline is given.
DEFAULT_TIMELINE_SCENARIOS = ("s3", "s4", "s7")
ATTEMPT_STATES = {"DISPATCHING", "ACTIVE", "CANCELLING"}
TERMINAL = {"DELIVERED", "FAILED", "REJECTED", "CANCELLED"}


# ---------------------------------------------------------------- reading ---

def to_number(text):
    """A finite float from a CSV cell, or None for empty and non-numeric cells."""
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def read_csv(path):
    """Rows (dicts) of a CSV file, or an empty list when it does not exist."""
    if not path.is_file():
        return []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def natural_key(text):
    """Sort s2 before s10."""
    return [int(part) if part.isdigit() else part for part in re.split(r"(\d+)", str(text))]


# A group is one setting, as metrics.py keeps them apart (SETTING): runs that
# differ in any of these are never mixed in one column.
GROUP_FIELDS = ("scenario", "backend", "robot", "doorway_look_first", "variant")
ROBOT_SHORT = {"carehome_delivery_robot": "custom robot", "turtlebot3_burger": "TurtleBot"}


def group_key(row):
    """(scenario, backend, robot, doorway_look_first, variant) of a summary or paired row."""
    return tuple("" if row.get(field) is None else str(row.get(field)) for field in GROUP_FIELDS)


def group_sort_key(key):
    return (natural_key(key[0]),) + tuple(key[1:])


def group_label(group, keys=()):
    """The scenario, plus each other setting that is not the same in every group shown."""
    lines = [group[0]]
    for index, field in enumerate(GROUP_FIELDS[1:], start=1):
        if field != "variant" and len({key[index] for key in keys} | {group[index]}) < 2:
            continue
        value = group[index]
        if not value:
            continue
        if field == "robot":
            value = ROBOT_SHORT.get(value, value)
        elif field == "doorway_look_first":
            value = "look-first" if value.lower() == "true" else "no look-first"
        lines.append(value)
    return "\n".join(lines)


def metric_values(rows, column, scale):
    """{group_key: {policy: [(pair_id, value)]}} for one summary.csv column."""
    groups = {}
    for row in rows:
        value = to_number(row.get(column))
        policy = row.get("policy")
        if value is None or policy not in POLICIES:
            continue
        groups.setdefault(group_key(row), {}).setdefault(policy, []).append((row.get("pair_id", ""), value * scale))
    return groups


def pair_differences(summary, paired, column, scale):
    """{group_key: [difference]} of adaptive minus fixed_order, one per pair.

    Uses paired_differences.csv when it has "<column>_difference"; otherwise (a
    metric it does not compare, or no such file) the difference is worked out
    from the two runs of each pair in summary.csv.
    """
    settings = {row.get("pair_id"): group_key(row) for row in summary}
    out = {}
    wanted = column + "_difference"
    if paired and any(wanted in row for row in paired):
        for row in paired:
            value = to_number(row.get(wanted))
            if row.get("row_type", "pair") != "pair" or value is None:
                continue
            # paired_differences.csv rows carry the setting; older files may lack variant.
            key = settings.get(row.get("pair_id")) or group_key(row)
            out.setdefault(key, []).append(value * scale)
        return out
    legs = {}
    for row in summary:
        value = to_number(row.get(column))
        if value is not None and row.get("policy") in POLICIES:
            legs.setdefault(row.get("pair_id"), {}).setdefault(row["policy"], []).append((row, value))
    for pair_id, found in legs.items():
        if len(found.get("fixed_order", ())) == 1 and len(found.get("adaptive", ())) == 1:
            row, adaptive = found["adaptive"][0]
            out.setdefault(group_key(row), []).append((adaptive - found["fixed_order"][0][1]) * scale)
    return out


def load_events(path):
    """Events of one events.jsonl; unreadable lines and non-object lines are skipped."""
    events = []
    try:
        stream = path.open(encoding="utf-8")
    except OSError:
        return events
    with stream:
        for line in stream:
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if isinstance(event, dict) and isinstance(event.get("event_type"), str):
                events.append(event)
    return events


def read_manifest(path):
    try:
        manifest = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return manifest if isinstance(manifest, dict) else {}


def find_pairs(outputs):
    """{pair_id: {policy: run folder}} for every pair-<id> folder under outputs.

    Handles both layouts: pair-<id>/<policy>/run-*/ (Gazebo) and pair-<id>/run-*/ (mock).
    The policy comes from the manifest, or from the folder name when it has none.
    """
    pairs = {}
    for manifest_path in sorted(outputs.glob("pair-*/**/run-*/manifest.json")):
        run = manifest_path.parent
        pair_folder = next((p for p in run.parents if p.name.startswith("pair-")), None)
        if pair_folder is None or not (run / "events.jsonl").is_file():
            continue
        manifest = read_manifest(manifest_path)
        policy = manifest.get("policy")
        mode = policy.get("mode") if isinstance(policy, dict) else None
        if mode not in POLICIES and run.parent.name in POLICIES:
            mode = run.parent.name
        if mode in POLICIES:
            pairs.setdefault(pair_folder.name[len("pair-"):], {}).setdefault(mode, run)
    return pairs


def resolve_pair(pairs, wanted):
    """The full pair id for an id, a "pair-" prefixed id or a unique prefix of one."""
    wanted = wanted[len("pair-"):] if wanted.startswith("pair-") else wanted
    if wanted in pairs:
        return wanted
    matches = [pair for pair in pairs if wanted and pair.startswith(wanted)]
    if len(matches) == 1:
        return matches[0]
    if len(matches) > 1:
        raise ValueError(f"pair id {wanted!r} is ambiguous: {', '.join(sorted(matches))}")
    raise ValueError(f"no pair {wanted!r} found in the outputs folder "
                     f"(known pairs: {', '.join(sorted(pairs)) or 'none'})")


def default_timeline_pairs(pairs):
    """One complete pair (both policies) of each of s3, s4 and s7, when there is one.

    Pair IDs are random, so the choice is the pair with the lowest seed, then the
    earliest start, then the pair ID: the same pair on every run of the script.
    """
    chosen = {}
    for pair_id in pairs:
        legs = pairs[pair_id]
        if not all(policy in legs for policy in POLICIES):
            continue
        manifest = read_manifest(legs["adaptive"] / "manifest.json")
        scenario = manifest.get("scenario")
        if scenario not in DEFAULT_TIMELINE_SCENARIOS:
            continue
        seed, started = manifest.get("seed"), manifest.get("started_at")
        rank = (seed if isinstance(seed, int) and not isinstance(seed, bool) else math.inf,
                number(started) if number(started) is not None else math.inf, pair_id)
        if scenario not in chosen or rank < chosen[scenario][0]:
            chosen[scenario] = (rank, pair_id)
    return [chosen[s][1] for s in DEFAULT_TIMELINE_SCENARIOS if s in chosen]


# --------------------------------------------------------------- timelines ---

def number(value):
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) \
        and math.isfinite(value) else None


def build_timeline(run):
    """What happened in one run, in seconds after readiness.

    Returns a dict with: end (last time shown), trolley_absent_at (or None) and
    requests, a list of dicts (id, room, priority, created, waits [(start, end, kind)],
    attempts [(start, end, outcome, blocked_from)], final (state, time) or None).
    Unknown events and events missing fields are skipped.
    """
    manifest = read_manifest(run / "manifest.json")
    events = [e for e in load_events(run / "events.jsonl") if e.get("source", "task_manager") == "task_manager"
              and number(e.get("timestamp")) is not None]
    ready = number(manifest.get("ready_at"))
    if ready is None:
        ready = next((e["timestamp"] for e in events if e["event_type"] == "ownership_changed"
                      and isinstance(e.get("details"), dict) and e["details"].get("ready")), None)
    if ready is None:
        ready = events[0]["timestamp"] if events else 0.0
    last_time = max((e["timestamp"] for e in events), default=ready)
    stopped = number(manifest.get("stopped_at"))
    end = (stopped if stopped is not None else last_time)
    requests, attempts = {}, {}

    def request(key):
        return requests.setdefault(key, dict(id=key, room=None, priority=None, created=None,
                                             changes=[], final=None))

    for event in events:
        kind, key, t = event["event_type"], event.get("request_id"), event["timestamp"]
        details = event.get("details") if isinstance(event.get("details"), dict) else {}
        if not key:
            continue
        if kind == "request_accepted":
            item = request(key)
            item.update(room=details.get("destination_id"), priority=details.get("priority"))
            created = number(details.get("created_at"))
            item["created"] = created if created is not None else t
        elif kind == "state_changed" and isinstance(details.get("new_state"), str):
            item = request(key)
            item["changes"].append((t, details["new_state"]))
            if details["new_state"] in TERMINAL:
                item["final"] = (details["new_state"], t)
        elif kind == "goal_submitted":
            attempt = dict(request=key, start=t, end=None, outcome=None, blocked=None)
            attempts[event.get("attempt_id") or f"{key}#{t}"] = attempt
            request(key)
            room = details.get("destination_id")
            if room and not requests[key]["room"]:
                requests[key]["room"] = room
        elif kind == "waiting_started":
            attempt = attempts.get(event.get("attempt_id"))
            if attempt is not None and attempt["blocked"] is None:
                attempt["blocked"] = t
        elif kind == "navigation_result":
            attempt = attempts.get(event.get("attempt_id"))
            if attempt is not None and attempt["end"] is None:
                attempt["end"] = t
                attempt["outcome"] = details.get("outcome")
    out = []
    for item in requests.values():
        if item["created"] is None and item["changes"]:
            item["created"] = item["changes"][0][0]
        waits = []
        changes = sorted(item["changes"], key=lambda change: change[0])
        for i, (t, state) in enumerate(changes):
            until = changes[i + 1][0] if i + 1 < len(changes) else end
            if state == "PENDING":
                waits.append((t, until, "waiting"))
            elif state == "POSTPONED":
                waits.append((t, until, "postponed"))
        item_attempts = []
        for attempt in sorted((a for a in attempts.values() if a["request"] == item["id"]),
                              key=lambda a: a["start"]):
            if attempt["end"] is None:
                # No result event: the attempt ends when the request leaves the attempt states.
                leave = next((t for t, state in changes if t > attempt["start"]
                              and state not in ATTEMPT_STATES), None)
                attempt["end"] = leave if leave is not None else end
            item_attempts.append((attempt["start"], attempt["end"], attempt["outcome"], attempt["blocked"]))
        out.append(dict(id=item["id"], room=item["room"] or "?", priority=item["priority"],
                        created=item["created"], waits=waits, attempts=item_attempts, final=item["final"]))
    out.sort(key=lambda r: (-(r["priority"] or 0), r["created"] if r["created"] is not None else 0, r["id"]))
    absent = number(manifest.get("trolley_absent_at"))
    shift = (lambda t: t - ready)
    for r in out:
        r["created"] = shift(r["created"]) if r["created"] is not None else None
        r["waits"] = [(shift(a), shift(b), k) for a, b, k in r["waits"]]
        r["attempts"] = [(shift(a), shift(b), o, shift(c) if c is not None else None)
                         for a, b, o, c in r["attempts"]]
        r["final"] = (r["final"][0], shift(r["final"][1])) if r["final"] else None
    return dict(end=shift(end), trolley_absent_at=shift(absent) if absent is not None else None,
                requests=out, scenario=manifest.get("scenario"))


def request_label(request):
    room = str(request["room"]).replace("_", " ").capitalize()
    return f"{room} (P{request['priority']})" if request["priority"] is not None else room


# ---------------------------------------------------------------- drawing ---

def pyplot():
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as error:
        raise SystemExit(f"plot_results needs matplotlib ({error}); install it with pip install matplotlib")
    plt.rcParams.update({"font.size": 9, "axes.labelsize": 9, "xtick.labelsize": 8, "ytick.labelsize": 8,
                         "legend.fontsize": 8, "axes.spines.top": False, "axes.spines.right": False,
                         "figure.dpi": 100})
    return plt


def policy_legend(fig, plt, extra=()):
    from matplotlib.lines import Line2D
    handles = [Line2D([], [], marker="o", linestyle="", color=COLOURS[p], label=p.replace("_", " "))
               for p in POLICIES] + list(extra)
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False,
               bbox_to_anchor=(0.5, 0.0))


def grid(plt, count, panel_size=(3.5, 2.7), columns=None):
    columns = columns or (2 if count <= 4 else 3)
    rows = math.ceil(count / columns)
    fig, axes = plt.subplots(rows, columns, figsize=(panel_size[0] * columns, panel_size[1] * rows + 0.4),
                             squeeze=False)
    flat = list(axes.flat)
    for unused in flat[count:]:
        unused.set_visible(False)
    return fig, flat[:count]


def plot_by_scenario(summary, path, plt):
    """results_by_scenario.png; returns False when no metric has any value."""
    panels = []
    for column, label, scale in METRICS:
        groups = metric_values(summary, column, scale)
        if groups:
            panels.append((label, groups))
    if not panels:
        return False
    keys = sorted({key for _, groups in panels for key in groups}, key=group_sort_key)
    fig, axes = grid(plt, len(panels))
    offset = 0.18
    for ax, (label, groups) in zip(axes, panels):
        for index, key in enumerate(keys):
            legs = groups.get(key, {})
            by_pair = {}
            for policy in POLICIES:
                for pair_id, value in legs.get(policy, []):
                    by_pair.setdefault(pair_id, {})[policy] = value
            for found in by_pair.values():  # a faint line joins the two runs of a pair
                if len(found) == 2:
                    ax.plot([index - offset, index + offset], [found["fixed_order"], found["adaptive"]],
                            color="#bbbbbb", linewidth=0.6, zorder=1)
            for side, policy in zip((-offset, offset), POLICIES):
                values = [value for _, value in legs.get(policy, [])]
                if not values:
                    continue
                spread = [index + side + (i - (len(values) - 1) / 2) * 0.025 for i in range(len(values))]
                ax.scatter(spread, values, s=16, color=COLOURS[policy], alpha=0.85, zorder=3, linewidths=0)
                ax.plot([index + side - 0.1, index + side + 0.1], [mean(values)] * 2, color=COLOURS[policy],
                        linewidth=2, zorder=4)
        ax.set_xticks(range(len(keys)))
        labels = [group_label(key, keys) for key in keys]
        ax.set_xticklabels(labels, fontsize=7 if any("\n" in label for label in labels) else 8)
        ax.set_xlim(-0.6, len(keys) - 0.4)
        ax.set_xlabel("Scenario")
        ax.set_ylabel(label)
        ax.grid(axis="y", linewidth=0.3, alpha=0.6)
        ax.set_ylim(bottom=0 if min(v for g in groups.values() for p in g.values() for _, v in p) >= 0 else None)
    from matplotlib.lines import Line2D
    policy_legend(fig, plt, [Line2D([], [], color="#444444", linewidth=2, label="mean")])
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=200)
    plt.close(fig)
    return True


def plot_differences(summary, paired, path, plt):
    """paired_differences.png; returns False when there is no complete pair with a value."""
    panels = []
    for column, label, scale in METRICS:
        groups = pair_differences(summary, paired, column, scale)
        if groups:
            panels.append((DIFFERENCE_LABELS.get(column, label), groups))
    if not panels:
        return False
    keys = sorted({key for _, groups in panels for key in groups}, key=group_sort_key)
    fig, axes = grid(plt, len(panels))
    for ax, (label, groups) in zip(axes, panels):
        ax.axhline(0, color="#555555", linewidth=0.8, zorder=1)
        for index, key in enumerate(keys):
            values = groups.get(key, [])
            if not values:
                continue
            spread = [index + (i - (len(values) - 1) / 2) * 0.05 for i in range(len(values))]
            ax.scatter(spread, values, s=18, color=COLOURS["adaptive"], alpha=0.85, zorder=3, linewidths=0)
            ax.plot([index - 0.25, index + 0.25], [mean(values)] * 2, color="#222222", linewidth=2, zorder=4)
        ax.set_xticks(range(len(keys)))
        labels = [group_label(key, keys) for key in keys]
        ax.set_xticklabels(labels, fontsize=7 if any("\n" in label for label in labels) else 8)
        ax.set_xlim(-0.6, len(keys) - 0.4)
        ax.set_xlabel("Scenario")
        ax.set_ylabel("\u0394 " + label)
        values = [v for found in groups.values() for v in found]
        if max(values) - min(values) < 1e-9 and abs(values[0]) < 1e-9:
            ax.set_ylim(-1, 1)  # all pairs equal: keep the axis readable instead of zooming in on noise
        ax.grid(axis="y", linewidth=0.3, alpha=0.6)
    from matplotlib.lines import Line2D
    fig.legend(handles=[Line2D([], [], marker="o", linestyle="", color=COLOURS["adaptive"], label="one pair"),
                        Line2D([], [], color="#222222", linewidth=2, label="mean"),
                        Line2D([], [], color="#555555", linewidth=0.8, label="no difference"),
                        Line2D([], [], linestyle="", label="\u0394 = adaptive minus fixed order")],
               loc="lower center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.0))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=200)
    plt.close(fig)
    return True


def draw_run(ax, timeline, policy, limit):
    """One timeline panel: a row per request, time in seconds after readiness."""
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    rows = timeline["requests"]
    colour = COLOURS[policy]
    for index, request in enumerate(rows):
        y = len(rows) - 1 - index
        for start, stop, kind in request["waits"]:
            if stop <= start:
                continue
            if kind == "postponed":
                ax.barh(y, stop - start, left=start, height=0.5, color="#F0E442", edgecolor="#8a7f00",
                        linewidth=0.5, zorder=2)
            else:
                ax.barh(y, stop - start, left=start, height=0.22, color="#cfcfcf", zorder=2)
        for start, stop, _, blocked in request["attempts"]:
            ax.barh(y, max(stop - start, 0.0), left=start, height=0.5, color=colour, alpha=0.9,
                    edgecolor="white", linewidth=0.6, zorder=3)
            if blocked is not None and stop > blocked:  # hatched: blocked and waiting inside the attempt
                ax.barh(y, stop - blocked, left=blocked, height=0.5, facecolor="none", edgecolor="white",
                        hatch="////", linewidth=0, zorder=4)
        if request["created"] is not None:
            ax.plot([request["created"]], [y], marker="|", color="black", markersize=14, markeredgewidth=1.4,
                    zorder=6, linestyle="")
        if request["final"]:
            state, t = request["final"]
            good = state == "DELIVERED"
            ax.plot([t], [y], marker="o" if good else "X", color="#009E73" if good else "#C00000",
                    markersize=7 if good else 8, markeredgecolor="white", markeredgewidth=0.6, zorder=7,
                    linestyle="")
        else:
            ax.plot([timeline["end"]], [y], marker="o", markerfacecolor="white", markeredgecolor="#555555",
                    markersize=6, zorder=7, linestyle="")
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([request_label(r) for r in reversed(rows)])
    ax.set_ylim(-0.7, max(len(rows) - 0.3, 0.7))
    ax.set_xlim(0, limit)
    ax.set_title(policy.replace("_", " "), loc="left", fontsize=9, color=colour, fontweight="bold", pad=3)
    ax.grid(axis="x", linewidth=0.3, alpha=0.6)
    if timeline["trolley_absent_at"] is not None:
        t = timeline["trolley_absent_at"]
        ax.axvline(t, color="#333333", linestyle="--", linewidth=1, zorder=1)
        ax.text(t, len(rows) - 0.35, " trolley removed", fontsize=7.5, va="bottom", ha="left", clip_on=False)
    return Line2D, Patch


def plot_timeline(pair_id, legs, path, plt):
    """timeline_<pair_id>.png with the fixed_order run above the adaptive run."""
    timelines = {policy: build_timeline(legs[policy]) for policy in POLICIES}
    limit = max(1.0, *(t["end"] for t in timelines.values()),
                *(t["trolley_absent_at"] or 0 for t in timelines.values()))
    limit *= 1.02
    heights = [max(len(t["requests"]), 1) for t in timelines.values()]
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7.2, 1.7 + 0.42 * sum(heights)),
                             gridspec_kw={"height_ratios": heights})
    for ax, policy in zip(axes, POLICIES):
        Line2D, Patch = draw_run(ax, timelines[policy], policy, limit)
    axes[-1].set_xlabel("Time since robot ready (s)")
    handles = [Patch(color=COLOURS["fixed_order"], label="attempt (fixed order)"),
               Patch(color=COLOURS["adaptive"], label="attempt (adaptive)"),
               Patch(facecolor=COLOURS["adaptive"], edgecolor="white", hatch="////", label="blocked, waiting"),
               Patch(color="#cfcfcf", label="queued"),
               Patch(facecolor="#F0E442", edgecolor="#8a7f00", label="postponed"),
               Line2D([], [], marker="|", color="black", linestyle="", markersize=10, label="created"),
               Line2D([], [], marker="o", color="#009E73", linestyle="", label="delivered"),
               Line2D([], [], marker="X", color="#C00000", linestyle="", label="failed"),
               Line2D([], [], marker="o", markerfacecolor="white", markeredgecolor="#555555", linestyle="",
                      label="unfinished")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, bbox_to_anchor=(0.5, 0.0),
               fontsize=7.5, columnspacing=1.0, handlelength=1.4)
    fig.tight_layout(rect=(0, 0.13, 1, 1))
    fig.savefig(path, dpi=200)
    plt.close(fig)


# ------------------------------------------------------------------- main ---

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--metrics", type=Path, default=HERE / "results",
                        help="folder with summary.csv and paired_differences.csv from experiments.metrics "
                             "(default: experiments/results)")
    parser.add_argument("--outputs", type=Path, default=HERE / "outputs",
                        help="folder with the pair-*/ run folders, used for timelines "
                             "(default: experiments/outputs)")
    parser.add_argument("--figures", type=Path, default=None,
                        help="folder for the PNG files (default: <metrics>/figures)")
    parser.add_argument("--timeline", nargs="+", metavar="PAIR_ID", default=None,
                        help="pair ids (or unique prefixes) to draw a timeline for; default is the first "
                             "complete pair of each of s3, s4 and s7 found under --outputs")
    args = parser.parse_args(argv)
    figures = args.figures or args.metrics / "figures"
    summary = read_csv(args.metrics / "summary.csv")
    if not summary:
        parser.error(f"no rows in {args.metrics / 'summary.csv'}; run experiments.metrics first")
    paired = read_csv(args.metrics / "paired_differences.csv")
    pairs = find_pairs(args.outputs) if args.outputs.is_dir() else {}
    if args.timeline:
        try:
            chosen = [resolve_pair(pairs, wanted) for wanted in args.timeline]
        except ValueError as error:
            parser.error(str(error))
        for pair_id in chosen:
            missing = [policy for policy in POLICIES if policy not in pairs[pair_id]]
            if missing:
                parser.error(f"pair {pair_id} has no {' or '.join(missing)} run under {args.outputs}")
    else:
        chosen = default_timeline_pairs(pairs)
    plt = pyplot()
    figures.mkdir(parents=True, exist_ok=True)
    written = []
    if plot_by_scenario(summary, figures / "results_by_scenario.png", plt):
        written.append("results_by_scenario.png")
    if plot_differences(summary, paired, figures / "paired_differences.png", plt):
        written.append("paired_differences.png")
    for pair_id in dict.fromkeys(chosen):
        name = f"timeline_{pair_id}.png"
        plot_timeline(pair_id, pairs[pair_id], figures / name, plt)
        written.append(name)
    if not written:
        parser.exit(1, f"Nothing to plot: no metric values in {args.metrics / 'summary.csv'}\n")
    print(f"Wrote {len(written)} figures ({', '.join(written)}) -> {figures.resolve()}")


if __name__ == "__main__":
    main()
