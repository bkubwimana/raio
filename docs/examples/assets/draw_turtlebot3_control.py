"""Draw the main control paths for the two filmed TurtleBot3 runs."""

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch


INK = "#18283a"
SECONDARY = "#465a70"
WIRE = "#677c91"
RAIO = ("#fff8f1", "#eed6c1", "#7d3a1a")
ROS = ("#f2f7fd", "#cfdeed", "#264b75")
BAR_WIDTH = 3.65
BOX_HEIGHT = 0.70
ROWS = (6.60, 5.55, 4.54, 3.59, 2.64, 1.69, 0.66)


def rounded(ax, left, bottom, width, height, *, fill, stroke, radius=0.10):
    ax.add_patch(FancyBboxPatch(
        (left, bottom), width, height,
        boxstyle=f"round,pad=0.00,rounding_size={radius}",
        facecolor=fill, edgecolor=stroke, linewidth=1.15, zorder=2,
    ))


def arrow(ax, start, end):
    ax.add_patch(FancyArrowPatch(
        start, end, arrowstyle="-|>", shrinkA=0, shrinkB=0,
        mutation_scale=13, linewidth=1.35, color=WIRE, zorder=3,
    ))


def block(ax, center, y, title, subtitle, colors, *, width=BAR_WIDTH):
    _, stroke, accent = colors
    rounded(ax, center - width / 2, y - BOX_HEIGHT / 2, width, BOX_HEIGHT,
            fill="white", stroke=stroke)
    ax.text(center, y + 0.105, title, ha="center", va="center",
            color=accent, fontsize=13.0, fontweight="bold")
    ax.text(center, y - 0.115, subtitle, ha="center", va="center",
            color=SECONDARY, fontsize=10.1)


def down(ax, x, upper, lower):
    arrow(ax, (x, upper - BOX_HEIGHT / 2 - 0.02),
          (x, lower + BOX_HEIGHT / 2 + 0.02))


def panel(ax, x, title, colors):
    fill, stroke, accent = colors
    rounded(ax, x, 0.15, 5.70, 7.55, fill=fill, stroke=stroke, radius=0.18)
    ax.text(x + 0.28, 7.34, title, ha="left", va="center", color=accent,
            fontsize=19, fontweight="bold")


def draw_raio(ax):
    panel(ax, 0.14, "Raio demo", RAIO)
    x = 2.99
    ingress, amcl, _, _, _, guard, wheels = ROWS
    block(ax, x, ingress, "Gazebo Transport", "LiDAR and wheel odometry", RAIO)
    block(ax, x, amcl, "AMCL", "Estimate the robot’s position", RAIO)
    down(ax, x, ingress, amcl)

    top, bottom = 4.89, 3.24
    rounded(ax, x - BAR_WIDTH / 2, bottom, BAR_WIDTH, top - bottom,
            fill="white", stroke=RAIO[1])
    ax.text(x, top - 0.31, "RouteNavigation", ha="center", va="center",
            color=RAIO[2], fontsize=13.0, fontweight="bold")
    ax.text(x, top - 0.81, "NavFn plans on the saved map", ha="center", va="center",
            color=INK, fontsize=12)
    ax.hlines(top - 1.06, x - 1.45, x + 1.45, color=RAIO[1], linewidth=1)
    ax.text(x, top - 1.38, "Raio’s path follower steers", ha="center", va="center",
            color=INK, fontsize=12)
    arrow(ax, (x, amcl - BOX_HEIGHT / 2 - 0.02), (x, top + 0.02))
    arrow(ax, (x, bottom - 0.02), (x, guard + BOX_HEIGHT / 2 + 0.02))
    ax.text(x + 0.14, 2.63, 'Requested velocity', ha='left', va='center',
            color=SECONDARY, fontsize=9.2)

    block(ax, x, guard, "ObstacleGuard", "Stop for an obstacle ahead", RAIO)
    block(ax, x, wheels, "Gazebo wheels", "Velocity sent via Gazebo Transport", RAIO)
    down(ax, x, guard, wheels)


def draw_stock(ax):
    panel(ax, 6.02, "Stock Nav2 on ROS 2", ROS)
    x = 8.10
    steps = (
        ("ros_gz bridge", "LiDAR and wheel odometry"),
        ("AMCL", "Estimate the robot’s position"),
        ("NavFn", "Plan a path"),
        ("MPPI", "Choose steering and speed"),
        ("Velocity smoother", "Limit changes in velocity"),
        ("Collision monitor", "Check commands against obstacles"),
        ("Gazebo wheels", "Velocity sent via ros_gz"),
    )
    for y, (title, subtitle) in zip(ROWS, steps, strict=True):
        block(ax, x, y, title, subtitle, ROS)
    for upper, lower in zip(ROWS, ROWS[1:]):
        down(ax, x, upper, lower)

    side_center, side_width = 10.91, 1.47
    for y, title in ((ROWS[2], "Global\ncostmap"), (ROWS[3], "Local\ncostmap")):
        rounded(ax, side_center - side_width / 2, y - 0.34, side_width, 0.68,
                fill="white", stroke=ROS[1])
        ax.text(side_center, y, title, ha="center", va="center",
                color=ROS[2], fontsize=10.3, fontweight="bold", linespacing=1.1)
        arrow(ax, (side_center - side_width / 2 - 0.03, y),
              (x + BAR_WIDTH / 2 + 0.03, y))


def main():
    fig, ax = plt.subplots(figsize=(12, 7.85), facecolor="white")
    fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
    ax.set(xlim=(0, 11.86), ylim=(0, 8.28))
    ax.axis("off")
    ax.text(0.15, 8.01, "TurtleBot3 control paths in Gazebo",
            color=INK, fontsize=21, va="center", fontweight="bold")
    draw_raio(ax)
    draw_stock(ax)
    output = Path(__file__).resolve().parent
    fig.savefig(output / "turtlebot3-control.png", dpi=155, facecolor="white")
    plt.close(fig)

    fig, (raio, stock) = plt.subplots(2, figsize=(6.05, 14.75), facecolor="white")
    fig.subplots_adjust(left=0, right=1, bottom=0.008, top=0.946, hspace=0.04)
    for axis, extent in ((raio, (0, 5.98)), (stock, (5.98, 11.86))):
        axis.set(xlim=extent, ylim=(0, 7.8))
        axis.axis("off")
    fig.text(0.025, 0.979, "TurtleBot3 control paths", fontsize=20,
             va="top", fontweight="bold", color=INK)
    draw_raio(raio)
    draw_stock(stock)
    fig.savefig(output / "turtlebot3-control-mobile.png", dpi=155, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
