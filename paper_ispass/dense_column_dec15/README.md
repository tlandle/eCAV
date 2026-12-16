# Dense column with the detector call charged to the contributors (Dec 15 to Dec 16)

Stamps ispass_dnjta (combined: measured execution time, service occupancy, radio tables) and ispass_dnjca
(computation only), 8 and 16 AVs, ten runs each, on the ns-3 host.

- Code: worktree branch dense-scale, commit 8cc5b91e (`detector_term_arrival.patch`): edge option
  `detector_term=arrival`. The slowest contributor's detector call delays the arrival of the input, the service is
  occupied for tracking and prediction. The scenario files come from `gen_dense_arr.py`.
- `dense_arr_cetus.sh`, `dense_arr_chain.sh`, `dense_arr_gatecheck.py`, `dense_arr_chain.log`: gate repetition,
  then repetitions 2 to 10 (21:02 to 07:02).
- `run_reduce.sh` runs the reducers: `table.txt` (collisions per arm, with the arms of Dec 9 and Dec 11 that did not
  change), `availability.txt`, `timing.txt`, `occupancy.txt`, `rate.txt`, `runs_n8.txt`, `runs_n16.txt`.
- `dnjta_n*.json`, `dnjca_n*.json`: per-run reductions written by the launcher.

| configuration | collisions, 8 AVs | 16 AVs | availability, 8 AVs | 16 AVs |
|---|---|---|---|---|
| computation only | 3 of 10 | 10 of 10 | 77% | 23% |
| combined | 0 of 10 | 10 of 10 | 87% | 24% |

Combined configuration: occupancy per invocation 35.4 ms (8 AVs) and 129.5 ms (16 AVs), 9.1% and 94.6% of the
invocations above the 50 ms input period, 13.9% and 67.2% of the inputs superseded, detector term 17.4 ms.
