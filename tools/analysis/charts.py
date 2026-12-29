"""How the notebook's charts look."""

from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Final

import matplotlib.pyplot as plt
from matplotlib.axes import Axes

STYLE: Final[Path] = Path(__file__).with_suffix(".mplstyle")

QUIET: Final[str] = "#666666"

# These tell apart in any order, for readers with a color vision deficiency too.
BLUE: Final[str] = "#257de0"
ORANGE: Final[str] = "#f47230"
AQUA: Final[str] = "#00b894"


@contextmanager
def chart(title: str, across: str, up: str) -> Iterator[Axes]:
    """Axes to draw on, which are shown at the end; a legend if anything on them has a name."""
    with plt.style.context(STYLE):
        figure, axes = plt.subplots(figsize=(8.0, 3.6), layout="constrained")
        axes.set(title=title, xlabel=across, ylabel=up)
        yield axes
        if axes.get_legend_handles_labels()[0]:
            axes.legend(loc="best")
        plt.show()
        plt.close(figure)


def reference(axes: Axes, at: float, name: str) -> None:
    """A dashed line up from `at`, with its name."""
    axes.axvline(at, color=QUIET, linewidth=1.2, linestyle=(0, (6, 4)), zorder=1)
    top = axes.get_xaxis_transform()
    axes.annotate(
        name, (at, 0.97), (6, 0), xycoords=top, textcoords="offset points", va="top", color=QUIET
    )
