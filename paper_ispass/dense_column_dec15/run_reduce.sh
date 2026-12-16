#!/usr/bin/env bash
# run_reduce.sh: reductions of the dense column with detector_term=arrival (stamps ispass_dnjta, ispass_dnjca), on cetus
cd ~/dense_wt || exit 1
PY=$(ls ~/anaconda3/envs/opencda310/bin/python ~/miniconda3/envs/opencda310/bin/python 2>/dev/null | head -1)
mkdir -p tmp/dense_arr_out
$PY tmp/dense_arr_table.py tmp > tmp/dense_arr_out/table.txt 2>&1
$PY tmp/dense_arr_cov.py experiment_results > tmp/dense_arr_out/availability.txt 2>&1
$PY tmp/dense_arr_timing.py experiment_results > tmp/dense_arr_out/timing.txt 2>&1
$PY tmp/dense_arr_rate.py experiment_results > tmp/dense_arr_out/rate.txt 2>&1
for n in 8 16; do $PY tmp/dense_arr_runs.py experiment_results $n > tmp/dense_arr_out/runs_n$n.txt 2>&1; done
wc -l tmp/dense_arr_out/*.txt
