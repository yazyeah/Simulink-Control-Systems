%% RUN_ALL  Master script for Continuous-Time Dynamical Systems & Control Simulation Suite
% Builds all Simulink models (.slx), runs all experiments & extensions,
% exports high-DPI white-background diagrams & plots, and saves verified metrics.

clc; close all;
t_start_all = tic;

rootDir = fileparts(fileparts(mfilename('fullpath')));
paths.root     = rootDir;
paths.models   = fullfile(rootDir, 'models');
paths.scripts  = fullfile(rootDir, 'scripts');
paths.diagrams = fullfile(rootDir, 'figures', 'diagrams');
paths.plots    = fullfile(rootDir, 'figures', 'plots');
paths.results  = fullfile(rootDir, 'results');

addpath(paths.scripts);
% Remove any stale .slx files before fresh regeneration to prevent shadowing warnings
delete(fullfile(paths.models, '*.slx'));

C = setup_plot_style();
all_metrics = struct();
all_metrics.matlab_version = version;
all_metrics.run_timestamp  = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));

all_metrics.linear_pi = sim01_linear_pi(paths, C);
all_metrics.vandevusse_cstr    = sim02_vandevusse_cstr(paths, C);
all_metrics.nonlinear_forced_ode    = sim03_nonlinear_forced_ode(paths, C);
all_metrics.turbo_alternator_agc    = sim04_turbo_alternator_agc(paths, C);
all_metrics.motor_nonlinearities    = sim05_motor_nonlinearities(paths, C);
all_metrics.third_order_circuit    = sim06_third_order_circuit(paths, C);
all_metrics.quarter_car_suspension   = sim07_quarter_car_suspension(paths, C);
all_metrics.dc_servo_motor   = sim08_dc_servo_motor(paths, C);

% Save verified metrics to both .mat and .json (convert complex poles to string/real+imag cleanly)
save(fullfile(paths.results, 'benchmark_metrics.mat'), 'all_metrics');
json_str = jsonencode(sanitize_for_json(all_metrics), 'PrettyPrint', true);
fid = fopen(fullfile(paths.results, 'benchmark_metrics.json'), 'w', 'n', 'UTF-8');
fwrite(fid, json_str, 'char');
fclose(fid);

fprintf('\n=============================================================\n');
fprintf('ALL 8 EXPERIMENT MODULES COMPLETED IN %.1f SECONDS!\n', toc(t_start_all));
fprintf('Models saved in   : %s\n', paths.models);
fprintf('Diagrams saved in : %s\n', paths.diagrams);
fprintf('Plots saved in    : %s\n', paths.plots);
fprintf('Metrics saved in  : %s\n', fullfile(paths.results, 'benchmark_metrics.json'));
fprintf('=============================================================\n');

function out = sanitize_for_json(in)
    if isstruct(in)
        f = fieldnames(in);
        out = struct();
        for i = 1:numel(f)
            out.(f{i}) = sanitize_for_json(in.(f{i}));
        end
    elseif isnumeric(in) && ~isreal(in)
        out = struct('real', real(in), 'imag', imag(in));
    elseif isnumeric(in)
        in(isinf(in)) = 1e99;
        in(isnan(in)) = -999;
        out = in;
    else
        out = in;
    end
end
