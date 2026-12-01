"""Draw a reproducible SVG from a scenario and a recorded simulation result."""

import argparse
from html import escape
import json
from pathlib import Path


def _xy(value):
    return (value["x"], value["y"]) if isinstance(value, dict) else value


def _panel(config, result, space, x_offset):
    physical = space == "physical"
    suffix = "phys" if physical else "virt"
    border = [_xy(point) for point in config[f"border_{suffix}"]]
    min_x, max_x = min(x for x, _ in border), max(x for x, _ in border)
    min_y, max_y = min(y for _, y in border), max(y for _, y in border)
    scale = min(390 / (max_x - min_x), 292 / (max_y - min_y))

    def pixel(point):
        x, y = _xy(point)
        return (x_offset + 225 + scale * (x - (min_x + max_x) / 2),
                229 - scale * (y - (min_y + max_y) / 2))

    def points(values):
        return " ".join(f"{x:.2f},{y:.2f}" for x, y in map(pixel, values))

    elements = [
        f'<text x="{x_offset + 30}" y="66" class="panel-title">{space.title()} space</text>',
        f'<polygon points="{points(border)}" class="border"/>',
    ]
    for obstacle in config.get(f"obstacles_{suffix}", []):
        elements.append(f'<polygon points="{points(obstacle)}" class="obstacle"/>')
    for index, user in enumerate(result["users"]):
        trajectory = user[f"{space}_trajectory"]
        if not trajectory:
            raise ValueError("this run does not contain recorded trajectories")
        color = ("#1168ae", "#007a63", "#8849a6", "#aa5517")[index % 4]
        elements.append(f'<polyline points="{points(trajectory)}" stroke="{color}" class="track"/>')
        x, y = pixel(trajectory[0])
        elements.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="4" fill="{color}"><title>Start</title></circle>')
        x, y = pixel(trajectory[-1])
        elements.append(f'<rect x="{x - 3:.2f}" y="{y - 3:.2f}" width="6" height="6" fill="{color}"><title>End</title></rect>')
        if physical:
            for event in user["resets"]:
                x, y = pixel(event)
                label = escape(f"User {user['id']} reset: {event['reason']} (frame {event['frame']})")
                elements.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="4" class="reset"><title>{label}</title></circle>')
    scalebar_x, scalebar_y = x_offset + 30, 395
    elements.append(f'<path d="M{scalebar_x} {scalebar_y}h{scale:.2f}" class="scale"/>')
    elements.append(f'<text x="{scalebar_x + scale + 7:.2f}" y="399">1 m</text>')
    return elements


def render(config, result, label):
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 447" role="img">',
        '<style>text{font:13px system-ui,sans-serif;fill:#183047}.title{font-size:21px;font-weight:700}'
        '.panel-title{font-size:15px;font-weight:600}.border{fill:#f2f7fb;stroke:#536f85}'
        '.obstacle{fill:#b2bdc6;stroke:#526474}.track{fill:none;stroke-width:2;stroke-linejoin:round}'
        '.reset{fill:#c02d32;stroke:white;stroke-width:1}.scale{stroke:#183047;stroke-width:2}</style>',
        '<rect width="900" height="447" fill="white"/>',
        f'<text x="30" y="31" class="title">{escape(label)}</text>',
    ]
    svg.extend(_panel(config, result, "physical", 0))
    svg.extend(_panel(config, result, "virtual", 450))
    svg.append('<text x="30" y="428">Circle: start · Square: end · Red: Reset · Colors distinguish users</text>')
    return "\n".join(svg + ["</svg>", ""])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        config = json.loads(args.scenario.read_text(encoding="utf-8-sig"))
        result = json.loads(args.run.read_text(encoding="utf-8-sig"))
        method = result.get("controller", "RDW")
        label = f"{args.scenario.stem} · {method} · {len(result['events'])} resets"
        args.output.write_text(render(config, result, label), encoding="utf-8")
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
