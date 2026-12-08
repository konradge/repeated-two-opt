#!/usr/bin/env python3
"""Plot benchmark CSV files as line charts.

Reads any CSV written by `benchmark` -- the per-run results (`--output`, one row per run)
or the per-move trace (`--trace`, one row per move), including files from older versions
of the benchmark with other column names -- and writes one SVG file per chart.
Standard library only, no matplotlib needed.

  scripts/plot_results.py results/large-2000-4000-1000moves.csv   # -> results/large-...-1000moves/*.svg
  scripts/plot_results.py results/*.csv -o figures/ --log-x --log-y

Results files: x = n, one line per algorithm, mean over iterations; one chart per metric
(time per move, its search and apply parts, preparation time, memory, total time, moves).
Trace files: x = move number, one chart per n, time per move (search + apply) per
algorithm, averaged over iterations and, for long runs, over buckets of consecutive moves;
plus one chart of the gain |delta| per move.
"""

from __future__ import annotations

import argparse
import csv
import html
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

# Fixed colour per algorithm, so an algorithm has the same colour in every chart
# and file. Validated categorical order; `naive` is the reference and stays neutral grey.
ALGORITHM_ORDER = ["treap", "redblack", "twolevel", "btree"]
PALETTE = [
    "#2a78d6",  # blue
    "#eb6834",  # orange
    "#1baf7a",  # aqua
    "#eda100",  # yellow
    "#e87ba4",  # magenta
    "#008300",  # green
    "#6250d6",  # violet
    "#e34948",  # red
]
NEUTRAL = "#7b7a75"
REFERENCE = {"naive"}

# Metrics of a results file, in display order. The first column present is used, so files
# from older benchmark versions (time_per_move_ms, memory_mib, time_s) still plot.
RESULT_METRICS = [
    ("move", ["move_ms", "time_per_move_ms"], "Time per move", "ms"),
    ("search", ["search_ms"], "Search part of a move (bestMove)", "ms"),
    ("apply", ["apply_ms"], "Update part of a move (apply)", "ms"),
    ("build", ["build_s"], "Preparation (constructor, O(n²))", "s"),
    ("build_memory", ["build_memory_mib"], "Heap after preparation", "MiB"),
    ("memory", ["peak_memory_mib", "memory_mib"], "Peak heap", "MiB"),
    ("total", ["total_s", "time_s"], "Total time", "s"),
    ("moves", ["moves"], "Moves performed", "moves"),
]

WIDTH, HEIGHT = 640, 360
MARGIN = {"left": 64, "right": 92, "top": 16, "bottom": 44}
TITLE_HEIGHT = 46   # title and note above the plot
LEGEND_ROW = 18
MAX_TRACE_POINTS = 400


# ---------------------------------------------------------------------------- reading

def read_csv(path: Path) -> tuple[list[dict[str, str]], str]:
    """Rows of a benchmark CSV and the command line from its `#` header, if any."""
    command = ""
    lines = []
    with path.open(newline="") as f:
        for line in f:
            if line.startswith("#"):
                command = command or line[1:].strip()
            elif line.strip():
                lines.append(line)
    return list(csv.DictReader(lines)), command


def number(value: str | None) -> float | None:
    try:
        x = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def mean(values: list[float]) -> float:
    return sum(values) / len(values)


# ---------------------------------------------------------------------------- charts

class Chart:
    def __init__(self, title: str, x_label: str, y_label: str, note: str = ""):
        self.title = title
        self.x_label = x_label
        self.y_label = y_label
        self.note = note
        self.series: dict[str, list[tuple[float, float]]] = {}


def results_charts(rows: list[dict[str, str]], metrics: set[str] | None) -> list[Chart]:
    charts = []
    columns = set(rows[0]) if rows else set()
    for key, candidates, title, unit in RESULT_METRICS:
        if metrics and key not in metrics:
            continue
        column = next((c for c in candidates if c in columns), None)
        if column is None:
            continue
        values: dict[str, dict[float, list[float]]] = defaultdict(lambda: defaultdict(list))
        for row in rows:
            n, y = number(row.get("n")), number(row.get(column))
            if n is not None and y is not None:
                values[row.get("algorithm", "?")][n].append(y)
        chart = Chart(title, "n (vertices)", f"{column} [{unit}]",
                      "mean over iterations" if any(
                          len(v) > 1 for per_n in values.values() for v in per_n.values()) else "")
        for algorithm, per_n in values.items():
            chart.series[algorithm] = sorted((n, mean(v)) for n, v in per_n.items())
        if any(len(s) for s in chart.series.values()):
            charts.append(chart)
    return charts


def bucket(points: list[tuple[float, float]]) -> tuple[list[tuple[float, float]], int]:
    """Averages runs of consecutive points so that at most MAX_TRACE_POINTS remain."""
    size = max(1, math.ceil(len(points) / MAX_TRACE_POINTS))
    if size == 1:
        return points, 1
    out = []
    for i in range(0, len(points), size):
        chunk = points[i:i + size]
        out.append((mean([p[0] for p in chunk]), mean([p[1] for p in chunk])))
    return out, size


def trace_charts(rows: list[dict[str, str]], metrics: set[str] | None) -> list[Chart]:
    # (n, algorithm, move) -> values over iterations
    time: dict[float, dict[str, dict[float, list[float]]]] = defaultdict(
        lambda: defaultdict(lambda: defaultdict(list)))
    gain: dict[float, dict[float, list[float]]] = defaultdict(lambda: defaultdict(list))
    for row in rows:
        n, move = number(row.get("n")), number(row.get("move"))
        search, apply_ = number(row.get("search_ms")), number(row.get("apply_ms"))
        delta = number(row.get("delta"))
        if n is None or move is None:
            continue
        if search is not None and apply_ is not None:
            time[n][row.get("algorithm", "?")][move].append(search + apply_)
        if delta is not None:
            gain[n][move].append(abs(delta))

    charts = []
    for n in sorted(time):
        if metrics and "move" not in metrics:
            break
        chart = Chart(f"Time per move during the run, n = {n:g}", "move",
                      "search_ms + apply_ms [ms]")
        sizes = set()
        for algorithm, per_move in time[n].items():
            points = sorted((m, mean(v)) for m, v in per_move.items())
            chart.series[algorithm], size = bucket(points)
            sizes.add(size)
        notes = ["mean over iterations"]
        if max(sizes) > 1:
            notes.append(f"each point averages {max(sizes)} consecutive moves")
        chart.note = "; ".join(notes)
        charts.append(chart)
    for n in sorted(gain):
        if metrics and "delta" not in metrics:
            break
        # The moves are the same for every algorithm, so this is one series.
        chart = Chart(f"Gain per move, n = {n:g}", "move", "|delta| (tour length saved)")
        points = sorted((m, mean(v)) for m, v in gain[n].items())
        chart.series["gain"], size = bucket(points)
        chart.note = f"each point averages {size} consecutive moves" if size > 1 else ""
        charts.append(chart)
    return charts


# ---------------------------------------------------------------------------- scales

class Scale:
    def __init__(self, lo: float, hi: float, a: float, b: float, log: bool):
        self.log = log and lo > 0
        if self.log:
            self.lo, self.hi = 10 ** math.floor(math.log10(lo)), 10 ** math.ceil(math.log10(hi))
        else:
            self.lo, self.hi = nice_range(lo, hi)
        self.a, self.b = a, b

    def __call__(self, v: float) -> float:
        if self.log:
            t = (math.log10(v) - math.log10(self.lo)) / (math.log10(self.hi) - math.log10(self.lo))
        else:
            t = (v - self.lo) / (self.hi - self.lo)
        return self.a + t * (self.b - self.a)

    def ticks(self) -> list[float]:
        if self.log:
            decades = range(round(math.log10(self.lo)), round(math.log10(self.hi)) + 1)
            steps = [1, 2, 5] if len(decades) <= 4 else [1]
            return [m * 10 ** d for d in decades for m in steps if m * 10 ** d <= self.hi * 1.0001]
        step = nice_step(self.hi - self.lo)
        first = math.ceil(self.lo / step - 1e-9)
        last = math.floor(self.hi / step + 1e-9)
        return [i * step for i in range(first, last + 1)]


def nice_step(span: float, target: int = 5) -> float:
    raw = span / target if span > 0 else 1
    magnitude = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10):
        if raw <= m * magnitude:
            return m * magnitude
    return 10 * magnitude


def nice_range(lo: float, hi: float) -> tuple[float, float]:
    lo = min(lo, 0) if lo >= 0 else lo  # magnitudes start at zero
    if hi == lo:
        hi = lo + 1
    step = nice_step(hi - lo)
    return math.floor(lo / step) * step, math.ceil(hi / step) * step


def fmt(v: float) -> str:
    if v == 0:
        return "0"
    a = abs(v)
    if a >= 1e6:
        return f"{v / 1e6:g}M"
    if a >= 1e4:
        return f"{v / 1e3:g}k"
    if a >= 100:
        return f"{v:.0f}"
    if a >= 1:
        return f"{v:.3g}"
    return f"{v:.2g}"


# ---------------------------------------------------------------------------- SVG

INK, MUTED, GRID, SURFACE = "#0b0b0b", "#52514e", "#e4e3df", "#ffffff"
FONT = "Helvetica, Arial, sans-serif"


def color_index(names: list[str]) -> dict[str, int | None]:
    """Fixed slot per algorithm; unknown names take the next free slots."""
    slots: dict[str, int | None] = {}
    taken = set()
    for name in names:
        if name in REFERENCE:
            slots[name] = None
        elif name in ALGORITHM_ORDER:
            slots[name] = ALGORITHM_ORDER.index(name)
            taken.add(slots[name])
    free = (i for i in range(len(PALETTE)) if i not in taken)
    for name in names:
        if name not in slots:
            slots[name] = next(free, None)
    return slots


def legend_rows(names: list[str], width: float) -> list[list[tuple[str, float]]]:
    """Legend entries with their x offsets, wrapped into rows."""
    rows: list[list[tuple[str, float]]] = [[]]
    x = 0.0
    for name in names:
        w = 24 + 6.5 * len(name) + 16
        if x + w > width and rows[-1]:
            rows.append([])
            x = 0.0
        rows[-1].append((name, x))
        x += w
    return rows


def render_svg(chart: Chart, slots: dict[str, int | None], log_x: bool, log_y: bool,
               title: bool) -> str:
    def stroke(name: str) -> str:
        slot = slots.get(name)
        return NEUTRAL if slot is None else PALETTE[slot]

    def dashed(name: str) -> bool:
        return slots.get(name) is None and len(chart.series) > 1

    names = [n for n, s in chart.series.items() if s]
    x0, x1 = MARGIN["left"], WIDTH - MARGIN["right"]
    legend = legend_rows(names, x1 - x0) if len(names) > 1 else []
    top = MARGIN["top"] + (TITLE_HEIGHT if title else 0) + LEGEND_ROW * len(legend)
    height = HEIGHT + top - MARGIN["top"]
    y0, y1 = height - MARGIN["bottom"], top

    points = [p for s in chart.series.values() for p in s]
    xs = [p[0] for p in points if not log_x or p[0] > 0]
    ys = [p[1] for p in points if not log_y or p[1] > 0]
    sx = Scale(min(xs), max(xs), x0, x1, log_x)
    if not sx.log and min(xs) > 0:  # x is n or a move number: do not force zero
        sx.lo, sx.hi = min(xs), max(xs)
        if sx.lo == sx.hi:
            sx.lo, sx.hi = sx.lo - 1, sx.hi + 1
    sy = Scale(min(ys), max(ys), y0, y1, log_y)

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{height}" '
           f'viewBox="0 0 {WIDTH} {height}" font-family="{FONT}" font-size="11">',
           f'<title>{html.escape(chart.title)}</title>',
           f'<rect width="{WIDTH}" height="{height}" fill="{SURFACE}"/>']
    if title:
        out.append(f'<text x="{x0}" y="{MARGIN["top"] + 10}" font-size="14" font-weight="bold" '
                   f'fill="{INK}">{html.escape(chart.title)}</text>')
        if chart.note:
            out.append(f'<text x="{x0}" y="{MARGIN["top"] + 28}" fill="{MUTED}">'
                       f'{html.escape(chart.note)}</text>')
    legend_top = MARGIN["top"] + (TITLE_HEIGHT if title else 0)
    for r, row in enumerate(legend):
        y = legend_top + r * LEGEND_ROW + 6
        for name, dx in row:
            dash = ' stroke-dasharray="5 3"' if dashed(name) else ""
            out.append(f'<line x1="{x0 + dx}" x2="{x0 + dx + 18}" y1="{y}" y2="{y}" '
                       f'stroke="{stroke(name)}" stroke-width="2.5"{dash}/>')
            out.append(f'<text x="{x0 + dx + 24}" y="{y + 4}" fill="{INK}">'
                       f'{html.escape(name)}</text>')

    # grid, axes and axis labels
    for t in sy.ticks():
        y = sy(t)
        out.append(f'<line x1="{x0}" x2="{x1}" y1="{y:.1f}" y2="{y:.1f}" stroke="{GRID}"/>')
        out.append(f'<text x="{x0 - 8}" y="{y + 4:.1f}" text-anchor="end" fill="{MUTED}">'
                   f'{fmt(t)}</text>')
    distinct = sorted({p[0] for p in points})
    for t in (distinct if len(distinct) <= 12 else sx.ticks()):
        if not (sx.lo <= t <= sx.hi) or (sx.log and t <= 0):
            continue
        x = sx(t)
        out.append(f'<line x1="{x:.1f}" x2="{x:.1f}" y1="{y0}" y2="{y0 + 4}" stroke="{MUTED}"/>')
        out.append(f'<text x="{x:.1f}" y="{y0 + 17}" text-anchor="middle" fill="{MUTED}">'
                   f'{fmt(t)}</text>')
    out.append(f'<line x1="{x0}" x2="{x1}" y1="{y0}" y2="{y0}" stroke="{MUTED}"/>')
    out.append(f'<text x="{(x0 + x1) / 2}" y="{height - 8}" text-anchor="middle" fill="{MUTED}">'
               f'{html.escape(chart.x_label)}{" (log)" if sx.log else ""}</text>')
    out.append(f'<text transform="translate(16 {(y0 + y1) / 2}) rotate(-90)" '
               f'text-anchor="middle" fill="{MUTED}">'
               f'{html.escape(chart.y_label)}{" (log)" if sy.log else ""}</text>')

    # lines and markers
    labels = []
    for name in names:
        visible = [(x, y) for x, y in chart.series[name]
                   if (not sx.log or x > 0) and (not sy.log or y > 0)]
        if not visible:
            continue
        color = stroke(name)
        dash = ' stroke-dasharray="6 4"' if dashed(name) else ""
        path = " ".join(f"{'M' if i == 0 else 'L'}{sx(x):.1f},{sy(y):.1f}"
                        for i, (x, y) in enumerate(visible))
        out.append(f'<path d="{path}" fill="none" stroke="{color}" stroke-width="2" '
                   f'stroke-linejoin="round" stroke-linecap="round"{dash}/>')
        if len(visible) <= 20:
            for x, y in visible:
                out.append(f'<circle cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="4" fill="{color}" '
                           f'stroke="{SURFACE}" stroke-width="2"/>')
        if len(names) > 1:
            labels.append([sy(visible[-1][1]), name, color, sx(visible[-1][0])])

    # direct labels at the line ends, pushed apart so they do not overlap
    labels.sort()
    for i in range(1, len(labels)):
        labels[i][0] = max(labels[i][0], labels[i - 1][0] + 13)
    overflow = labels[-1][0] - y0 if labels and labels[-1][0] > y0 else 0
    for label in labels:
        label[0] -= overflow
    for y, name, color, x in labels:
        out.append(f'<line x1="{x + 6:.1f}" x2="{x1 + 10}" y1="{y:.1f}" y2="{y:.1f}" '
                   f'stroke="{color}" stroke-width="1.5"/>')
        out.append(f'<text x="{x1 + 14}" y="{y + 4:.1f}" fill="{INK}">{html.escape(name)}</text>')
    out.append("</svg>")
    return "\n".join(out) + "\n"


def slug(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__.split("\n\n")[0],
        epilog="Results files plot every metric present over n; trace files plot time and "
               "gain per move. Metrics: " + ", ".join(m[0] for m in RESULT_METRICS) + ", delta.")
    parser.add_argument("csv", nargs="+", type=Path, help="benchmark results or trace CSV files")
    parser.add_argument("-o", "--output", type=Path,
                        help="folder for the SVG files (default: next to each CSV, named "
                             "like it without .csv); files are named <csv name>-<chart>.svg")
    parser.add_argument("--metrics", help="comma-separated subset of the metrics to plot")
    parser.add_argument("--algorithms", help="comma-separated subset of the algorithms to plot")
    parser.add_argument("--log-x", action="store_true", help="logarithmic x axis")
    parser.add_argument("--log-y", action="store_true",
                        help="logarithmic y axis (default: only for results charts whose "
                             "values span more than a factor of 100)")
    parser.add_argument("--no-title", action="store_true",
                        help="leave out the title, e.g. when the figure gets a LaTeX caption")
    args = parser.parse_args()

    metrics = set(args.metrics.split(",")) if args.metrics else None
    keep = set(args.algorithms.split(",")) if args.algorithms else None
    written = 0
    for path in args.csv:
        rows, _ = read_csv(path)
        if keep:
            rows = [r for r in rows if r.get("algorithm") in keep]
        if not rows:
            print(f"{path}: no data rows, skipped", file=sys.stderr)
            continue
        is_trace = "move" in rows[0] and "n" in rows[0]
        if not is_trace and "n" not in rows[0]:
            print(f"{path}: neither a results nor a trace CSV (no column n), skipped",
                  file=sys.stderr)
            continue
        charts = trace_charts(rows, metrics) if is_trace else results_charts(rows, metrics)
        slots = color_index(list(dict.fromkeys(r.get("algorithm", "?") for r in rows)))
        folder = args.output or path.with_suffix("")
        folder.mkdir(parents=True, exist_ok=True)
        for chart in charts:
            ys = [y for s in chart.series.values() for _, y in s if y > 0]
            log_y = args.log_y or (bool(ys) and max(ys) / min(ys) > 100 and not is_trace)
            target = folder / f"{path.stem}-{slug(chart.title)}.svg"
            target.write_text(render_svg(chart, slots, args.log_x, log_y, not args.no_title))
            print(f"wrote {target}")
            written += 1
    if not written:
        print("nothing to plot", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
