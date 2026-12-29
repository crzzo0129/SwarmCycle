"""Build the offline SwarmCycle demo using the shared CAD and motion scripts."""

from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
TEMPLATE = HERE / "demo.html.in"
THREE_JS = HERE.parents[1] / "viewer_lib" / "three.min.js"
OUTPUT = ROOT / "hardware" / "demos" / "zipper_demo" / "index.html"


def main() -> None:
    html = TEMPLATE.read_text(encoding="utf-8")
    layout = (HERE.parent / "layout.css").read_text(encoding="utf-8")
    html = html.replace("/* SCENE_LAYOUT */", layout, 1)
    three = THREE_JS.read_text(encoding="utf-8")
    if "/* THREE_BUNDLE */" not in html:
        raise RuntimeError("Missing /* THREE_BUNDLE */ placeholder in demo.html.in")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(html.replace("/* THREE_BUNDLE */", three, 1), encoding="utf-8")
    print(f"Wrote {OUTPUT} ({OUTPUT.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
