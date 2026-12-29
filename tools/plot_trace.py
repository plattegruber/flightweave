#!/usr/bin/env python3
"""Turn a flightweave trace CSV into one fixed-view SVG.

    python3 tools/plot_trace.py trace.csv out.svg [--agent ID] [--title TEXT]
                                                  [--required-gap M] [--width PX]

The picture is a locked wide view, drawn with equal scales in metres:

  * top:     XY projection (travel axis Y to the right, X up)
  * middle:  YZ projection (Y to the right, Z up)
  * bottom:  speed against time, and the smallest realised swept gap against time

Every trajectory is one polyline coloured by id; a hollow circle marks its start and a cross
its finish. Obstacles are drawn as outlines, the intruder as its track with outlines where it
appeared and where it was last seen. --agent draws one agent heavily and fades the rest.

Standard library only. The input is the CSV written by fwhost::write_trace (see
host/include/flightweave_host/trace.h for the columns).
"""

import argparse
import colorsys
import csv
import math
import sys


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Plot a flightweave trace CSV as an SVG.")
    parser.add_argument("trace", help="trace CSV written by flightweave_school --trace")
    parser.add_argument("output", help="SVG file to write")
    parser.add_argument("--agent", type=int, default=None, help="highlight this agent id")
    parser.add_argument("--title", default=None, help="title (default: the trace file name)")
    parser.add_argument("--required-gap", type=float, default=1.0,
                        help="required surface gap drawn in the gap strip, m (default 1)")
    parser.add_argument("--width", type=int, default=1200, help="picture width, px")
    parser.add_argument("--max-points", type=int, default=300,
                        help="most points per polyline (trajectories are thinned evenly)")
    return parser.parse_args(argv)


def number(text):
    if text is None or text == "":
        return None
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def read_trace(path):
    """Returns (agents, obstacles, intruders); agents maps id -> dict of column lists."""
    agents = {}
    obstacles = {}
    intruders = {}
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            kind = row.get("kind", "")
            x, y, z = number(row.get("x")), number(row.get("y")), number(row.get("z"))
            time = number(row.get("time"))
            if x is None or y is None or z is None or time is None:
                continue
            try:
                ident = int(row.get("id", ""))
            except ValueError:
                continue
            radius = number(row.get("radius")) or 0.0
            if kind == "obstacle":
                obstacles[ident] = {"p": (x, y, z), "r": radius}
            elif kind in ("intruder", "vessel"):
                entry = intruders.setdefault(ident, {"t": [], "p": [], "r": radius})
                entry["t"].append(time)
                entry["p"].append((x, y, z))
            elif kind == "agent":
                entry = agents.setdefault(ident, {"t": [], "p": [], "speed": [], "gap": [],
                                                  "r": radius, "finish": None})
                vx, vy, vz = number(row.get("vx")), number(row.get("vy")), number(row.get("vz"))
                speed = None
                if vx is not None and vy is not None and vz is not None:
                    speed = math.sqrt(vx * vx + vy * vy + vz * vz)
                entry["t"].append(time)
                entry["p"].append((x, y, z))
                entry["speed"].append(speed)
                entry["gap"].append(number(row.get("closest_gap")))
                fx = number(row.get("finish_x"))
                fy = number(row.get("finish_y"))
                fz = number(row.get("finish_z"))
                if fx is not None and fy is not None and fz is not None:
                    entry["finish"] = (fx, fy, fz)
    return agents, obstacles, intruders


def thin(points, limit):
    if len(points) <= limit or limit < 2:
        return points
    step = (len(points) - 1) / (limit - 1)
    return [points[int(round(i * step))] for i in range(limit)]


def nice_step(span, target):
    if span <= 0:
        return 1.0
    raw = span / max(target, 1)
    power = 10.0 ** math.floor(math.log10(raw))
    for factor in (1, 2, 5, 10):
        if raw <= factor * power:
            return factor * power
    return 10 * power


def ticks(low, high, target):
    step = nice_step(high - low, target)
    first = math.ceil(low / step - 1e-9) * step
    values = []
    value = first
    while value <= high + 1e-9:
        values.append(0.0 if abs(value) < step * 1e-9 else value)
        value += step
    return values


def label(value):
    return ("%.0f" % value) if abs(value - round(value)) < 1e-9 else ("%g" % value)


def colour(index, count):
    hue = (index * 0.61803398875) % 1.0 if count > 12 else index / max(count, 1)
    r, g, b = colorsys.hls_to_rgb(hue, 0.42, 0.75)
    return "#%02x%02x%02x" % (int(r * 255), int(g * 255), int(b * 255))


class Panel:
    """A rectangle of the picture with a linear map from data to pixels."""

    def __init__(self, left, top, width, height, x_range, y_range):
        self.left, self.top, self.width, self.height = left, top, width, height
        self.x0, self.x1 = x_range
        self.y0, self.y1 = y_range
        if self.x1 <= self.x0:
            self.x1 = self.x0 + 1.0
        if self.y1 <= self.y0:
            self.y1 = self.y0 + 1.0

    def px(self, x):
        return self.left + (x - self.x0) / (self.x1 - self.x0) * self.width

    def py(self, y):
        return self.top + self.height - (y - self.y0) / (self.y1 - self.y0) * self.height

    def scale(self):
        return self.width / (self.x1 - self.x0)

    def frame(self, out, x_label, y_label, x_target=10, y_target=4):
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#fbfbfd" '
                   'stroke="#555" stroke-width="1"/>' % (self.left, self.top, self.width, self.height))
        for value in ticks(self.x0, self.x1, x_target):
            x = self.px(value)
            out.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#e3e3ea" '
                       'stroke-width="1"/>' % (x, self.top, x, self.top + self.height))
            out.append('<text x="%.1f" y="%.1f" class="tick" text-anchor="middle">%s</text>'
                       % (x, self.top + self.height + 13, label(value)))
        for value in ticks(self.y0, self.y1, y_target):
            y = self.py(value)
            out.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#e3e3ea" '
                       'stroke-width="1"/>' % (self.left, y, self.left + self.width, y))
            out.append('<text x="%.1f" y="%.1f" class="tick" text-anchor="end">%s</text>'
                       % (self.left - 5, y + 3.5, label(value)))
        out.append('<text x="%.1f" y="%.1f" class="axis" text-anchor="middle">%s</text>'
                   % (self.left + self.width / 2, self.top + self.height + 27, x_label))
        out.append('<text x="%.1f" y="%.1f" class="axis" text-anchor="middle" '
                   'transform="rotate(-90 %.1f %.1f)">%s</text>'
                   % (self.left - 40, self.top + self.height / 2, self.left - 40,
                      self.top + self.height / 2, y_label))

    def clip(self, out, name):
        out.append('<clipPath id="%s"><rect x="%.1f" y="%.1f" width="%.1f" height="%.1f"/></clipPath>'
                   % (name, self.left, self.top, self.width, self.height))

    def polyline(self, out, points, stroke, width, opacity, clip, dash=None):
        if len(points) < 2:
            return
        text = " ".join("%.1f,%.1f" % (self.px(x), self.py(y)) for x, y in points)
        extra = ' stroke-dasharray="%s"' % dash if dash else ""
        out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="%.2f" '
                   'stroke-opacity="%.2f" stroke-linejoin="round" clip-path="url(#%s)"%s/>'
                   % (text, stroke, width, opacity, clip, extra))


def projection(out, panel, clip, axes, agents, obstacles, intruders, order, colours, highlight,
               max_points):
    a, b = axes
    for obstacle in obstacles.values():
        p = obstacle["p"]
        out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#d9d9e0" fill-opacity="0.6" '
                   'stroke="#444" stroke-width="1.4" clip-path="url(#%s)"/>'
                   % (panel.px(p[a]), panel.py(p[b]), obstacle["r"] * panel.scale(), clip))
    for intruder in intruders.values():
        points = [(p[a], p[b]) for p in intruder["p"]]
        panel.polyline(out, thin(points, max_points), "#c0182b", 1.6, 0.9, clip, dash="6 4")
        for p in (intruder["p"][0], intruder["p"][-1]):
            out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="none" stroke="#c0182b" '
                       'stroke-width="1.4" clip-path="url(#%s)"/>'
                       % (panel.px(p[a]), panel.py(p[b]), intruder["r"] * panel.scale(), clip))
    # The highlighted agent is drawn last so that it lies on top.
    drawn = [i for i in order if i != highlight] + ([highlight] if highlight in agents else [])
    for ident in drawn:
        agent = agents[ident]
        chosen = ident == highlight
        faded = highlight in agents and not chosen
        stroke = colours[ident]
        points = thin([(p[a], p[b]) for p in agent["p"]], max_points)
        panel.polyline(out, points, stroke, 2.6 if chosen else 1.1, 0.25 if faded else 0.9, clip)
        opacity = 0.3 if faded else 1.0
        start = agent["p"][0]
        out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#fff" stroke="%s" stroke-width="1.2" '
                   'stroke-opacity="%.2f" clip-path="url(#%s)"/>'
                   % (panel.px(start[a]), panel.py(start[b]), 3.6 if chosen else 2.4, stroke, opacity,
                      clip))
        if agent["finish"] is not None:
            x, y = panel.px(agent["finish"][a]), panel.py(agent["finish"][b])
            arm = 4.5 if chosen else 3.0
            out.append('<path d="M%.1f %.1f L%.1f %.1f M%.1f %.1f L%.1f %.1f" stroke="%s" '
                       'stroke-width="1.3" stroke-opacity="%.2f" clip-path="url(#%s)"/>'
                       % (x - arm, y - arm, x + arm, y + arm, x - arm, y + arm, x + arm, y - arm,
                          stroke, opacity, clip))
        if chosen:
            end = agent["p"][-1]
            out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="none" stroke="%s" '
                       'stroke-width="1.6" clip-path="url(#%s)"/>'
                       % (panel.px(end[a]), panel.py(end[b]),
                          max(agent["r"] * panel.scale(), 2.0), stroke, clip))


def build_svg(agents, obstacles, intruders, args):
    order = sorted(agents)
    colours = {ident: colour(i, len(order)) for i, ident in enumerate(order)}
    highlight = args.agent

    xs, ys, zs = [], [], []
    for agent in agents.values():
        for p in agent["p"]:
            xs.append(p[0]); ys.append(p[1]); zs.append(p[2])
        if agent["finish"] is not None:
            xs.append(agent["finish"][0]); ys.append(agent["finish"][1]); zs.append(agent["finish"][2])
    for obstacle in obstacles.values():
        p, r = obstacle["p"], obstacle["r"]
        xs += [p[0] - r, p[0] + r]; ys += [p[1] - r, p[1] + r]; zs += [p[2] - r, p[2] + r]
    # The view is fixed by the agents and obstacles; of the intruder only the point where it
    # appeared is kept in view, and its track runs off the frame.
    for intruder in intruders.values():
        p, r = intruder["p"][0], intruder["r"]
        xs += [p[0] - r, p[0] + r]; ys += [p[1] - r, p[1] + r]; zs += [p[2] - r, p[2] + r]
    if not ys:
        xs, ys, zs = [0.0, 1.0], [0.0, 1.0], [0.0, 1.0]

    def padded(values, least):
        low, high = min(values), max(values)
        pad = max(0.04 * (high - low), 5.0)
        low, high = low - pad, high + pad
        if high - low < least:
            mid = (low + high) / 2
            low, high = mid - least / 2, mid + least / 2
        return low, high

    y_range = padded(ys, 20.0)
    x_range = padded(xs, 20.0)
    z_range = padded(zs, 20.0)

    margin_left, margin_right, gap = 62, 150, 46
    width = max(args.width, 500)
    plot_width = width - margin_left - margin_right
    scale = plot_width / (y_range[1] - y_range[0])
    # Equal scales; a very tall cross-section is capped by shrinking the whole view.
    tallest = max(x_range[1] - x_range[0], z_range[1] - z_range[0]) * scale
    if tallest > 520:
        scale *= 520 / tallest
    used_width = (y_range[1] - y_range[0]) * scale
    xy_height = (x_range[1] - x_range[0]) * scale
    yz_height = (z_range[1] - z_range[0]) * scale
    strip_height = 120
    top = 44
    xy = Panel(margin_left, top, used_width, xy_height, y_range, x_range)
    yz = Panel(margin_left, xy.top + xy_height + gap, used_width, yz_height, y_range, z_range)

    times = [t for agent in agents.values() for t in agent["t"]]
    t_range = (min(times), max(times)) if times else (0.0, 1.0)
    speeds = [s for agent in agents.values() for s in agent["speed"] if s is not None]
    gaps = [g for agent in agents.values() for g in agent["gap"] if g is not None]
    speed_range = (0.0, max(speeds) * 1.08 if speeds and max(speeds) > 0 else 1.0)
    speed_panel = Panel(margin_left, yz.top + yz_height + gap, plot_width, strip_height, t_range,
                        speed_range)
    gap_low = min(min(gaps), 0.0) if gaps else 0.0
    gap_high = min(max(gaps), 30.0) if gaps else 1.0
    gap_high = max(gap_high, args.required_gap * 2.0, gap_low + 1.0)
    gap_panel = Panel(margin_left, speed_panel.top + strip_height + gap, plot_width, strip_height,
                      t_range, (gap_low - 0.05 * (gap_high - gap_low), gap_high))
    height = gap_panel.top + strip_height + 40

    out = []
    out.append('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
               'font-family="Helvetica, Arial, sans-serif">' % (width, height, width, height))
    out.append('<style>.tick{font-size:10px;fill:#444}.axis{font-size:11px;fill:#222}'
               '.title{font-size:15px;font-weight:bold;fill:#111}.note{font-size:10px;fill:#444}'
               '.legend{font-size:10px;fill:#222}</style>')
    out.append('<rect width="%d" height="%d" fill="#ffffff"/>' % (width, height))
    title = args.title if args.title else args.trace
    out.append('<text x="%d" y="22" class="title">%s</text>' % (margin_left, escape(title)))
    count_note = "%d agents, %d obstacle(s), %d intruder(s); t = %s to %s s" % (
        len(agents), len(obstacles), len(intruders), label(round(t_range[0], 2)),
        label(round(t_range[1], 2)))
    if highlight is not None:
        count_note += "; agent %d highlighted" % highlight if highlight in agents else \
            "; agent %d is not in the trace" % highlight
    out.append('<text x="%d" y="36" class="note">%s. Circle: start, cross: finish, dashed red: '
               'intruder track.</text>' % (margin_left, escape(count_note)))
    out.append("<defs>")
    xy.clip(out, "clip_xy")
    yz.clip(out, "clip_yz")
    speed_panel.clip(out, "clip_speed")
    gap_panel.clip(out, "clip_gap")
    out.append("</defs>")

    xy.frame(out, "y, m", "x, m", 12, 4)
    projection(out, xy, "clip_xy", (1, 0), agents, obstacles, intruders, order, colours, highlight,
               args.max_points)
    yz.frame(out, "y, m", "z, m", 12, 4)
    projection(out, yz, "clip_yz", (1, 2), agents, obstacles, intruders, order, colours, highlight,
               args.max_points)

    speed_panel.frame(out, "time, s", "speed, m/s", 12, 4)
    for ident in order:
        agent = agents[ident]
        chosen = ident == highlight
        faded = highlight in agents and not chosen
        points = [(t, s) for t, s in zip(agent["t"], agent["speed"]) if s is not None]
        speed_panel.polyline(out, thin(points, args.max_points), colours[ident],
                             2.2 if chosen else 0.9, 0.2 if faded else 0.8, "clip_speed")
    if highlight in agents:
        agent = agents[highlight]
        points = [(t, s) for t, s in zip(agent["t"], agent["speed"]) if s is not None]
        speed_panel.polyline(out, thin(points, args.max_points), colours[highlight], 2.2, 1.0,
                             "clip_speed")

    gap_panel.frame(out, "time, s", "min swept gap, m", 12, 4)
    smallest = {}
    for agent in agents.values():
        for t, g in zip(agent["t"], agent["gap"]):
            if g is not None and (t not in smallest or g < smallest[t]):
                smallest[t] = g
    series = sorted(smallest.items())
    ceiling = gap_panel.y1
    gap_panel.polyline(out, thin([(t, min(g, ceiling * 2)) for t, g in series], args.max_points),
                       "#333333", 1.4, 0.9, "clip_gap")
    if highlight in agents:
        agent = agents[highlight]
        points = [(t, min(g, ceiling * 2)) for t, g in zip(agent["t"], agent["gap"]) if g is not None]
        gap_panel.polyline(out, thin(points, args.max_points), colours[highlight], 2.0, 1.0,
                           "clip_gap")
    if gap_panel.y0 <= args.required_gap <= gap_panel.y1:
        y = gap_panel.py(args.required_gap)
        out.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="#c0182b" stroke-width="1" '
                   'stroke-dasharray="5 3"/>' % (gap_panel.left, y, gap_panel.left + gap_panel.width, y))
        out.append('<text x="%.1f" y="%.1f" class="note" fill="#c0182b">required %s m</text>'
                   % (gap_panel.left + gap_panel.width + 6, y + 3.5, label(args.required_gap)))
    if series:
        t_min, g_min = min(series, key=lambda item: item[1])
        out.append('<text x="%.1f" y="%.1f" class="note">smallest %.2f m at %.2f s</text>'
                   % (gap_panel.left + 6, gap_panel.top + 12, g_min, t_min))

    # Legend: ids in colour, in columns to the right of the projections.
    legend_x = width - margin_right + 14
    rows = max(1, int((speed_panel.top - gap - top) // 12))
    for i, ident in enumerate(order):
        column, row = divmod(i, rows)
        x = legend_x + column * 46
        y = top + 8 + row * 12
        weight = ' font-weight="bold"' if ident == highlight else ""
        out.append('<rect x="%.1f" y="%.1f" width="10" height="3" fill="%s"/>' % (x, y - 4, colours[ident]))
        out.append('<text x="%.1f" y="%.1f" class="legend"%s>%d</text>' % (x + 13, y, weight, ident))
    out.append("</svg>")
    return "\n".join(out) + "\n"


def escape(text):
    return (str(text).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
            .replace('"', "&quot;"))


def main(argv):
    args = parse_args(argv)
    try:
        agents, obstacles, intruders = read_trace(args.trace)
    except OSError as error:
        print("plot_trace: cannot read %s: %s" % (args.trace, error), file=sys.stderr)
        return 2
    if not agents:
        print("plot_trace: %s holds no agent rows" % args.trace, file=sys.stderr)
        return 2
    svg = build_svg(agents, obstacles, intruders, args)
    try:
        with open(args.output, "w", encoding="utf-8") as handle:
            handle.write(svg)
    except OSError as error:
        print("plot_trace: cannot write %s: %s" % (args.output, error), file=sys.stderr)
        return 2
    print("plot_trace: %s: %d agents, %d bytes" % (args.output, len(agents), len(svg)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
