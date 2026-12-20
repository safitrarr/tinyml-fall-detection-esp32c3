"""Ekspor distribusi durasi inferensi dari keluaran formal Fase 7."""

import argparse
import csv
from collections import Counter
from pathlib import Path

import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inference", "--inferensi", dest="inference", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    with args.inference.open(encoding="utf-8-sig", newline="") as file:
        counts = Counter((r["kelas_acuan"], round(float(r["infer_ms"]) * 10)) for r in csv.DictReader(file))
    durations = [d for _, d in counts]
    if not durations or {k for k, _ in counts} != {"FALL", "ADL"}:
        parser.error("Keluaran inferensi harus mencakup FALL dan ADL.")
    index = list(range(min(durations), max(durations) + 1))
    colors = {"FALL": "#0F172A", "ADL": "#2563EB"}
    args.output.mkdir(parents=True, exist_ok=True)
    with plt.rc_context({
        "font.family": "DejaVu Sans", "font.size": 9, "axes.labelsize": 9,
        "axes.titlesize": 10, "legend.fontsize": 9, "xtick.labelsize": 8,
        "ytick.labelsize": 8, "svg.fonttype": "path",
    }):
        fig, ax = plt.subplots(figsize=(14 / 2.54, 8.2 / 2.54), constrained_layout=True)
        for kelas, offset in (("FALL", -0.21), ("ADL", 0.21)):
            heights = [counts[(kelas, i)] for i in index]
            bars = ax.bar(
                [i + offset for i in index], heights, 0.34,
                label=f"{kelas} (n = {sum(heights)})", color=colors[kelas],
            )
            ax.bar_label(bars, labels=[str(n) if n else "" for n in heights], padding=3, fontsize=8)
        ax.set_xticks(index, [f"{i / 10:.1f}".replace(".", ",") for i in index])
        ax.set(xlabel="Waktu inferensi (ms)", ylabel="Jumlah inferensi",
               ylim=(0, max(counts.values()) * 1.16))
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#D1D5DB", linewidth=0.6)
        ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.01), ncol=2, frameon=False)
        asset = args.output / "inference_time_distribution"
        fig.savefig(asset.with_suffix(".png"), dpi=600, facecolor="white")
        fig.savefig(asset.with_suffix(".svg"), facecolor="white")
        plt.close(fig)


if __name__ == "__main__":
    main()
