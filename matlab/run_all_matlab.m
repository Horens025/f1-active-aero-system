% RUN_ALL_MATLAB Master driver for F1 Active Aerodynamics MATLAB post-processing
clear; clc; close all;

fprintf('=== F1 Active Aerodynamics System: MATLAB Analysis ===\n');
lookup = postprocess_active_aero(fullfile('..', 'results', 'aero_table.csv'));
results = lap_time_comparison(lookup);
fprintf('Done! Figures saved in ../results/figures/\n');
