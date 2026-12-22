# Selective LoRa communication for ROS 2 / Nav2

Selected implementation source code and analysis scripts accompanying the article
*Implementation and Experimental Evaluation of Selective LoRa Communication for ROS 2/Nav2 Autonomous Navigation with Offboard Computation*
by Takuya Kobayashi, Yuto Tokugi and Takashi Kawamura (Shinshu University).

- Repository: https://github.com/kawamlab/selective-lora-ros2-nav2
- Processed experimental dataset (version-specific DOI): https://doi.org/10.5281/zenodo.25532695

## Reproduce the result figures

Download the processed-data ZIP from the dataset record. Do not extract it into the Git repository. Python 3.12 is the tested version.

```sh
python -m venv .venv
```

Activate the environment (`source .venv/bin/activate` on Linux/macOS or
`.venv\Scripts\Activate.ps1` in Windows PowerShell), then run:

```sh
python -m pip install -r requirements.txt
python reproduce.py --data /path/to/LoRa_processed_experimental_data_v1.0.zip
```

On Windows replace the example path with the actual ZIP path (quote paths with spaces).
The `--data` argument also accepts the extracted dataset directory. Use
`--output another_directory` for repeat runs. The entry point verifies the
CSV checksums, runs the six plotting scripts in a temporary directory, and
leaves the input dataset and repository unchanged.

Output directories:

- `reproduced_results/manuscript_figures/`: 13 PDF panels labelled by the revised manuscript's figure numbers.
- `reproduced_results/all_generated_plots/`: all plot outputs, including diagnostic and historical alternatives.
- `reproduced_results/manuscript_tables/`: authoritative TeX result tables copied from the dataset, not recalculated.

The supplied scripts reproduce plots corresponding to Figures 9, 10 and 12–18 from the processed measurements. Fonts, final manuscript cropping, panel assembly and captions can differ. Figure 11 (original trajectory-density rendering), original motion-capture and ROS bag recordings, and the complete raw-to-processed pipeline are not included. See the dataset README for evaluation scopes and counts. Historical script-generated candidate tables are not the authoritative tables; in particular, Table 14 uses the confirmed stop-window evidence.

## Experiments and source paths

The manuscript experiment names are used in the public figure output names. Historical identifiers in configurations, CSVs and script directories remain unchanged to preserve provenance and compatibility.

| Manuscript experiment | Evaluation | Legacy identifier / plot source |
|---|---|---|
| 1-A | Indoor navigation, Wi-Fi vs LoRa | `plot_revisions/legacy_boxplots.py` |
| 1-B | Supplementary navigation / physical goal and stop measurements | E7; `Exp1B_Exp2A_paper_figures_20261222/build.py` |
| 2-A | Additional payload and navigation outcomes / update intervals | E4-related legacy analyses; `Exp1B_Exp2A_paper_figures_20261222/` |
| 2-B | Stationary link, UART rate and reception-check interval | E2; `E2_paper_figures_and_remaining_tasks/` |
| 3 | Extrapolation gain sensitivity | E3; `E3_confirmed_figures_tables_20261222/` |
| 4-A | Stationary communication versus distance and environment | E1-A; `E1A_paper_figures_tables_20261222/` |

All plot source paths in the table are under `plot_revisions/` unless already given explicitly. The identifier E1-A does **not** refer to manuscript Experiment 1-A.

## Implementation source

- `implementation/communication_confirm/`: ROS 2 package snapshot containing the state/command interface, TF extrapolation, navigation task and logging. Alternative historical nodes (including Kalman and non-text variants) are retained for context, not claimed as evaluated methods. Configuration filenames `E3_pilot.yaml` and `E7_pilot.yaml` refer to Experiment 3 and Experiment 1-B; they are not a complete record of every trial.
- `implementation/stationary_link/`: UART/LoRa stationary-test utilities and Experiment 2-B configurations. `config/e2/` contains the main test configurations (legacy E2); `config/experiment_2b.json` and `config/experiment_4a.json` are illustrative configurations, not complete records of actual RF parameters or run conditions.
- `plot_revisions/`: numerical plot source.
- `reproduce.py`: entry point for processed-data plot reproduction.

The ROS portion requires ROS 2 Humble, Nav2, hardware drivers, serial interfaces, and the custom `connection_interfaces` package (not included). The archive is not a turn-key navigation stack. A few original absolute workspace paths were generalized to `/tmp/com_ws`; configure paths and hardware before use. The stationary-link command-line interface can be inspected using `python implementation/stationary_link/run_experiment.py --help`. Hardware execution was not tested as part of preparing this release. Do not use these research snapshots as a safety-certified control system.

## Citation

When reporting results based on these materials, cite the associated article and the specific Zenodo dataset version identified above.

## License

The source code and analysis scripts in this repository are licensed under the Apache License, Version 2.0 (see [LICENSE](LICENSE)). The companion experimental dataset is distributed separately under the terms stated on its Zenodo record. Third-party dependencies retain their own licenses.
