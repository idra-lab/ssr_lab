"""Plot style shared by the turtlesim and LIMO plots: one fixed colour per series."""

# Colour, line, marker and drawing order (zorder: higher = on top) of each series.
STYLE = {
    'reference': dict(color='#257de0', linestyle='-', linewidth=2.0, zorder=4),
    'measured': dict(color='#f47230', linestyle='none', marker='o', markersize=3.5, zorder=2),
    'odometry': dict(color='#f2a600', linestyle='--', linewidth=2.0, zorder=3),
    'estimate': dict(color='#00b894', linestyle='-', linewidth=2.0, zorder=3),
}
