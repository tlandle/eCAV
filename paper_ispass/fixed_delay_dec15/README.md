# Fixed-delay experiment, rerun of Dec 15 (stamp ispass_fid13)

I2V object sharing and prediction sharing at the straight crossing (70 km/h), computation-only and combined
configurations, seven added delays, ten runs per cell (280 runs), on atlas.

- Code: worktree at develop 5b4fd4b5 (the commit of the Nov 20 set, ispass_fid11), branch fid-arrival, with
  `fid_arrival.patch` (applied by `edit_fidarr.py`): service occupancy on, the detector call delays the arrival of the
  input, the service is occupied for tracking and prediction. Options by environment (`ECAV_SERVICE_OCCUPANCY=on`,
  `ECAV_DETECTOR_TERM=arrival`), because two more edge options would exceed the length limit of the run directory name.
- `chain.sh`, `chain.log`: reference run without the options, gate (`gatecheck.py`), full set (20:53 to 02:30).
- `reduce.py`, `reduced.txt`: runs without a collision / successful runs / runs per added delay for the Nov 20 set and
  the rerun, thresholds, timing terms.

Result: the largest delay with at least nine of ten runs free of a collision is 1,800 ms in the four cells, as in the
Nov 20 set, also under the success criterion. Detector call 12.6 to 13.1 ms at the arrival, tracking and prediction
3.3 to 4.8 ms of occupancy, 0.3 to 0.5% of the inputs superseded.
