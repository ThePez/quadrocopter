"""Combine the remote and drone PCBs into one JLCPCB panel with KiKit.

Layout: remote on the left, drone on the right, remote centred vertically
against the drone, joined by mouse-bite tabs across a 2 mm gap.

Run from anywhere:
    python3 make_panel.py
Then export fab files with:
    kikit fab jlcpcb --no-assembly panel.kicad_pcb fab_out

The panel is a generated file: edit the two source boards, then re-run this.
"""
from pathlib import Path

from kikit.panelize import Origin, Panel
from kikit.units import mm
from pcbnew import VECTOR2I
from shapely.geometry import LineString, box

HERE = Path(__file__).resolve().parent
REMOTE = HERE.parent / "remote" / "remote.kicad_pcb"
DRONE = HERE.parent / "drone" / "drone.kicad_pcb"
OUTPUT = HERE / "panel.kicad_pcb"

# Board outlines (mm), measured from Edge.Cuts. Update if either outline changes.
REMOTE_W, REMOTE_H = 150, 75
DRONE_W, DRONE_H = 50, 80

GAP = 2 * mm              # space between boards (JLC wants about 2 mm for routed tabs)
TAB_W = 3 * mm            # width of each tab
TAB_OVERLAP = 1 * mm      # how far each tab reaches into a board so the union is solid
BITE_DIAMETER = 0.5 * mm  # mouse-bite drill size
BITE_SPACING = 0.9 * mm   # centre-to-centre spacing of the bite holes

# The remote is 5 mm shorter than the drone, so it is centred vertically against
# it (2.5 mm above and below) rather than hanging from the top.
REMOTE_DY = (DRONE_H - REMOTE_H) / 2 * mm

# Place the panel in the middle of an A4 sheet (297 x 210 mm). Y0 is the top of
# the drone, which is also the top of the panel.
PANEL_W = REMOTE_W + GAP / mm + DRONE_W
X0 = (297 - PANEL_W) / 2 * mm
Y0 = (210 - DRONE_H) / 2 * mm

# Tabs must sit on the straight part of the facing edges. The remote has 5 mm
# corner radii (the drone's are only 1 mm), so its right edge runs straight from
# 7.5 to 72.5 mm down the panel. The first and last tabs start TAB_INSET mm in
# from where those curves end, and the rest are spaced evenly between them.
# Tab centres are in mm measured DOWN from the top of the panel (the drone's
# top edge, 0 to 80). With the current layout the drone's left edge has parts
# or copper only 1.2 to 1.9 mm away at the first three tabs, so look at the
# tabs in KiCad whenever either board's edge changes.
REMOTE_RADIUS = 5   # mm, corner radius of the remote outline
TAB_INSET = 2       # mm between where a corner curve ends and the first tab
TAB_COUNT = 4

_first = REMOTE_DY / mm + REMOTE_RADIUS + TAB_INSET + TAB_W / mm / 2
_last = REMOTE_DY / mm + REMOTE_H - REMOTE_RADIUS - TAB_INSET - TAB_W / mm / 2
TAB_Y_OFFSETS_MM = [
    _first + i * (_last - _first) / (TAB_COUNT - 1) for i in range(TAB_COUNT)
]


def append_board(panel, path, tag, x, y, inherit_drc):
    """Add one board to the panel with its top-left corner at (x, y).

    Nets are prefixed with `tag` so GND, VCC etc. from the two boards stay
    separate. Reference designators are left alone so the silkscreen is
    unchanged. KiKit can only carry DRC rules over from one board, so
    `inherit_drc` is True for one board and False for the other.
    """
    return panel.appendBoard(
        str(path),
        VECTOR2I(int(x), int(y)),
        origin=Origin.TopLeft,
        netRenamer=lambda _n, name, tag=tag: f"{tag}-{name}" if name else name,
        inheritDrc=inherit_drc,
    )


def main():
    if not TAB_Y_OFFSETS_MM:
        raise SystemExit("Fill in TAB_Y_OFFSETS_MM first: no tabs means the boards fall apart.")

    panel = Panel(str(OUTPUT))
    panel.inheritDesignSettings(str(REMOTE))
    panel.inheritProperties(str(REMOTE))
    panel.inheritTitleBlock(str(REMOTE))
    if hasattr(panel, "setCopperLayers"):
        panel.setCopperLayers(4)

    remote_right = X0 + REMOTE_W * mm
    drone_left = remote_right + GAP

    append_board(panel, REMOTE, "remote", X0, Y0 + REMOTE_DY, inherit_drc=True)
    append_board(panel, DRONE, "drone", drone_left, Y0, inherit_drc=False)

    cuts = []
    for y_mm in TAB_Y_OFFSETS_MM:
        y_mid = Y0 + y_mm * mm
        y_top, y_bot = y_mid - TAB_W / 2, y_mid + TAB_W / 2
        # The tab bridges the gap and overlaps both boards slightly.
        panel.appendSubstrate(
            box(remote_right - TAB_OVERLAP, y_top, drone_left + TAB_OVERLAP, y_bot)
        )
        # Mouse bites run along each board edge, across the tab. KiKit shifts
        # the holes to one side of each line's direction, so the remote's line
        # runs bottom-to-top: that puts both sets of holes in the gap, not
        # inside either board.
        cuts.append(LineString([(remote_right, y_bot), (remote_right, y_top)]))
        cuts.append(LineString([(drone_left, y_top), (drone_left, y_bot)]))

    panel.makeMouseBites(cuts, diameter=BITE_DIAMETER, spacing=BITE_SPACING)
    panel.save()
    print(f"Wrote {OUTPUT}")


if __name__ == "__main__":
    main()
