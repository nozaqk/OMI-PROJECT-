"""Render the routed chip layout to a PNG with KLayout (run under Xvfb).

Usage (from CI):
  GDS=<path.gds> PNG=<out.png> xvfb-run -a klayout -nc -r tools/render_gds.py

Loads the GDS, flattens the hierarchy for display, zooms to the whole die and
saves a PNG. Exits the application when done so the CI step does not hang.
"""
import os

import pya

gds = os.environ["GDS"]
out = os.environ["PNG"]
size = int(os.environ.get("PNG_SIZE", "4000"))

view = pya.LayoutView()
view.load_layout(gds)
view.max_hier()
view.zoom_fit()
view.save_image(out, size, size)
print(f"wrote {out} ({size}x{size}) from {gds}")
pya.Application.instance().exit(0)
