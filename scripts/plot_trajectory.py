from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

def csv_path() -> Path:
    candidates = [
        Path("output/trajectory.csv"),
        Path(__file__).resolve().parents[1] / "output" / "trajectory.csv",
    ]
    for path in candidates:
        if path.is_file():
            return path
    raise SystemExit("output/trajectory.csv not found. Run ekf_fusion first.")


def main() -> None:
    path = csv_path()
    df = pd.read_csv(path)

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot(df["gt_x"], df["gt_y"], color="black", linewidth=2.0, label="Ground truth")

    gps = df.dropna(subset=["noisy_gps_x", "noisy_gps_y"])
    ax.scatter(
        gps["noisy_gps_x"],
        gps["noisy_gps_y"],
        s=22,
        c="0.55",
        alpha=0.75,
        linewidths=0,
        label="Noisy GPS",
        zorder=3,
    )
    ax.plot(
        df["imu_only_x"],
        df["imu_only_y"],
        color="red",
        linestyle="--",
        linewidth=1.5,
        label="IMU-only",
    )
    ax.plot(df["ekf_x"], df["ekf_y"], color="blue", linewidth=2.0, label="EKF fused")

    ax.set_title("EKF sensor fusion trajectory")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.axis("equal")
    ax.grid(True)
    ax.legend(loc="best")
    fig.tight_layout()

    out = path.parent / "trajectory_plot.png"
    fig.savefig(out, dpi=150)
    print(f"Saved {out}")


if __name__ == "__main__":
    main()
