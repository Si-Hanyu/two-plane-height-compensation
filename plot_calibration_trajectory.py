"""Render the two-plane Eye-to-Hand ray-intersection calibration schematic."""

from pathlib import Path


def plot(output: Path = Path("eye_to_hand_height_trajectory.png")) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch, Rectangle

    reference_heights = (50, 250)
    target_height = 150
    camera_x, camera_z = 0, 330
    board_x, board_width, board_height = 360, 100, 16
    figure, axis = plt.subplots(figsize=(12, 8))

    axis.add_patch(Rectangle((-30, 300), 60, 40, facecolor="#1d4ed8", edgecolor="#172554"))
    axis.plot((-20, 20), (290, 290), color="#111827", linewidth=4)
    axis.scatter((0,), (292,), s=90, color="#f59e0b", zorder=5)
    axis.annotate("Fixed industrial camera\n(Eye-to-Hand)", (camera_x, camera_z),
                  xytext=(-140, 390), arrowprops={"arrowstyle": "->"}, fontsize=11)

    axis.axvline(board_x + board_width / 2, color="#475569", linestyle=":", alpha=.6)
    for height, color, label in (
        (reference_heights[0], "#2563eb", "Reference plane Z1 = 50 mm"),
        (target_height, "#f59e0b", "Target plane Z3 = 150 mm"),
        (reference_heights[1], "#dc2626", "Reference plane Z2 = 250 mm"),
    ):
        axis.add_patch(Rectangle((board_x, height - board_height / 2), board_width, board_height,
                                 facecolor=color, edgecolor="#1e293b", alpha=.88))
        axis.plot((20, board_x), (292, height), color=color, alpha=.25, linewidth=1)
        axis.plot((20, board_x + board_width), (292, height), color=color, alpha=.25, linewidth=1)
        axis.text(board_x + board_width + 12, height, label, va="center", fontsize=10)

    axis.add_patch(FancyArrowPatch((board_x + board_width / 2, 48), (board_x + board_width / 2, 252),
                                   arrowstyle="<->", mutation_scale=16, color="#dc2626", linewidth=2))
    axis.text(board_x + board_width / 2 - 18, 150, "Board moves\nbetween Z1 and Z2",
              ha="right", va="center", color="#b91c1c", fontsize=11)
    axis.text(95, 20, "Calibrate at Z1 and Z2. For each pixel, use the two intersections to define a 3D ray.",
              fontsize=11, color="#334155")
    axis.set_title("Two-Plane 2D Eye-to-Hand Calibration: Ray-Intersection Setup", fontsize=16, weight="bold")
    axis.set_xlabel("Horizontal installation direction")
    axis.set_ylabel("Height Z (mm)")
    axis.set_xlim(-180, 600)
    axis.set_ylim(0, 450)
    axis.grid(alpha=.2)
    axis.set_aspect("equal", adjustable="box")
    figure.savefig(output, dpi=180, bbox_inches="tight")
    plt.close(figure)


if __name__ == "__main__":
    plot()
    print(f"Diagram: {Path('eye_to_hand_height_trajectory.png').resolve()}")
