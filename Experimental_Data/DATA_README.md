# Experimental data

Supporting data for the EE 457 final project, Autonomous Parts Delivery in a Simulated Manufacturing Warehouse.

- `Warehouse_Formal_Results.csv`: all ten valid formal trials (five scenarios, two strategies). `Formal_Evaluation_Aggregates.json` summarizes the results.
- `Formal_Trials/`: the original trial JSON and experiment log for each scenario and strategy. The CSV columns `source_archive` and `source_entry` identify the original backup archives; these archives are not included here. The corresponding extracted JSON and log are in the named strategy/scenario folder.
- `Integrated_Demonstration/`: the original successful terminal log and recovered records. See `Recovered_Data/135_Integrated_Batch_Recovery_Notes.txt` for how these records were recovered. Only six logged traffic checkpoints are available, and integrated delivery errors are controller estimates, not independent ground truth.
- `Validation_Results/`: selected collision-monitor and moving-traffic records. These support the deliberate contact test and localization diagnostic, respectively; they are separate from the ten formal trials. Files named Derived Metrics are calculated from recorded results.

The two baseline mission timeouts are valid formal outcomes. An earlier temporary-blockage attempt was excluded because LiDAR data became stale; a pilot setup failure and a later failed integrated initialization are also outside the reported successful-run data. Their records, full setup and pose logs, raw contact captures, additional development checks, screenshots, and original ZIP archives are retained in the full evidence backup, not this submission subset.

There is one matched trial per scenario and strategy. The results are descriptive, not a statistical reliability estimate. The contact monitor detects reported contacts; continuous clearance and aisle-rule compliance were not independently audited. No new simulation measurements were generated when preparing this subset.
