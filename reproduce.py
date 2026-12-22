"""Generate manuscript-related plots from the paired Zenodo processed dataset."""
import argparse
import csv
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parent
SHARED = "Exp1B_Exp2A_paper_figures_20261222"
E2 = "E2_paper_figures_and_remaining_tasks"
E3 = "E3_confirmed_figures_tables_20261222"
E1A = "E1A_paper_figures_tables_20261222/E1A_trial_analysis"
FIGURES = {
    "Figure06.pdf": "Figure09_Exp1A_completion_time.pdf",
    "Figure07.pdf": "Figure10_Exp1A_travel_distance.pdf",
    f"{SHARED}/Exp1-B/goal_position_error.pdf": "Figure12a_Exp1B_position_error.pdf",
    f"{SHARED}/Exp1-B/goal_yaw_error.pdf": "Figure12b_Exp1B_yaw_error.pdf",
    f"{SHARED}/data/Figure09_ecdf_candidate.pdf": "Figure13_Exp2A_update_intervals.pdf",
    f"{SHARED}/Exp2-A/Figure10a_old_completion_time.pdf": "Figure14a_Exp2A_completion_time.pdf",
    f"{SHARED}/Exp2-A/Figure10b_old_travel_distance.pdf": "Figure14b_Exp2A_travel_distance.pdf",
    f"{E2}/E2_rtt.pdf": "Figure15_Exp2B_rtt.pdf",
    f"{E3}/figures/B1_linear_residual.pdf": "Figure16a_Exp3_translation_residual.pdf",
    f"{E3}/figures/B2_rotation_residual.pdf": "Figure16b_Exp3_rotation_residual.pdf",
    f"{E3}/figures/A1_linear_motion.pdf": "Figure17a_Exp3_translation_motion.pdf",
    f"{E3}/figures/A2_rotation_motion.pdf": "Figure17b_Exp3_rotation_motion.pdf",
    f"{E1A}/figures/A_combined.pdf": "Figure18_Exp4A_communication.pdf",
}


def extract_archive(source, destination):
    with zipfile.ZipFile(source) as archive:
        for member in archive.infolist():
            target = (destination / member.filename).resolve()
            if not target.is_relative_to(destination.resolve()):
                raise ValueError(f"Unsafe archive path: {member.filename}")
        archive.extractall(destination)


def verify_data(data):
    with (data / "DATA_INDEX.csv").open(newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        p = (data / row["file"]).resolve()
        if not p.is_relative_to(data.resolve()):
            raise ValueError(f"Invalid data index entry: {row['file']}")
        content = p.read_bytes()
        if len(content) != int(row["bytes"]) or hashlib.sha256(content).hexdigest() != row["sha256"]:
            raise ValueError(f"Data integrity check failed: {row['file']}")
    print(f"Verified {len(rows)} indexed CSV files.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", required=True, type=Path, help="Zenodo ZIP or extracted dataset directory")
    parser.add_argument("--output", type=Path, default=Path("reproduced_results"), help="New or empty output directory")
    args = parser.parse_args()
    source, output = args.data.resolve(), args.output.resolve()
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        parser.error("Output directory must be new or empty.")
    with tempfile.TemporaryDirectory(prefix="lora_reproduce_") as tmp:
        tmp = Path(tmp)
        if source.is_dir():
            data = source
        else:
            data = tmp / "data"
            data.mkdir()
            extract_archive(source, data)
        verify_data(data)
        work = tmp / "work"
        shutil.copytree(ROOT / "plot_revisions", work)
        shutil.copytree(data / "plot_revisions", work, dirs_exist_ok=True)
        jobs = [
            ("legacy_boxplots.py", []),
            (f"{SHARED}/data/plot_new.py", [str(work / SHARED / "data")]),
            (f"{SHARED}/build.py", []),
            (f"{E2}/make_e2_paper.py", []),
            (f"{E3}/plot_e3.py", []),
            (f"{E1A}/code/plot_results.py", []),
        ]
        env = dict(os.environ, MPLBACKEND="Agg")
        for script, extra in jobs:
            subprocess.run([sys.executable, str(work / script), *extra], check=True, env=env)
        output.mkdir(parents=True, exist_ok=True)
        figures = output / "manuscript_figures"
        figures.mkdir()
        for relative, public_name in FIGURES.items():
            shutil.copy2(work / relative, figures / public_name)
        # Preserve other generated outputs, including historical diagnostic plots.
        diagnostics = output / "all_generated_plots"
        for path in sorted(work.rglob("*")):
            if path.is_file() and path.suffix.lower() in {".pdf", ".png"}:
                target = diagnostics / path.relative_to(work)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(path, target)
        shutil.copytree(data / "manuscript_tables", output / "manuscript_tables")
        print(f"Generated {len(FIGURES)} manuscript-related panels; all plots and reference tables: {output}")


if __name__ == "__main__":
    main()
