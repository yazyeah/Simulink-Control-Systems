function metrics = sim05_motor_nonlinearities(paths, C)
% SIM05_MOTOR_NONLINEARITIES  Motor-Gear Nonlinearities
% Motor-load-gear transfer function: omega_o(s)/Ea(s) = 0.2083 / (s + 1.71)
% Three nonlinear elements compared against linear baseline:
%   1. Amplifier Saturation (+/-5 V, 10 V step input)
%   2. Motor Dead Zone (-2 to +2 V, sine amplitude 5, freq 1 rad/s, with integrator)
%   3. Backlash in Gears (deadband width 0.15, sine freq 1 rad/s, A=1 [Fig.3] & A=5 [text])
% Extension (Appendix B): Amplitude-dependent distortion sweep, FFT harmonic
% spectrum, and closed-loop PI integrator windup vs back-calculation anti-windup.

    fprintf('\n=== Running Motor-Gear Nonlinearities: Motor-Load-Gear Nonlinearities ===\n');
    metrics = struct();

    %% 1. Amplifier Saturation Model (Step 10 V, Saturation +/-5 V)
    mdl_sat = 'mdl_tut3_saturation';
    if bdIsLoaded(mdl_sat), close_system(mdl_sat, 0); end
    new_system(mdl_sat); load_system(mdl_sat);
    set_param(mdl_sat, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');

    add_block('simulink/Sources/Step',               [mdl_sat '/Step 10V'],        'Position', [30 85 65 115],    'Time', '1', 'Before', '0', 'After', '10');
    add_block('simulink/Discontinuities/Saturation', [mdl_sat '/Saturation'],      'Position', [135 45 175 75],   'UpperLimit', '5', 'LowerLimit', '-5');
    add_block('simulink/Continuous/Transfer Fcn',    [mdl_sat '/Motor Nonlinear'], 'Position', [240 37 345 83],   'Numerator', '[0.2083]', 'Denominator', '[1 1.71]');
    add_block('simulink/Continuous/Transfer Fcn',    [mdl_sat '/Motor Linear'],    'Position', [240 122 345 168], 'Numerator', '[0.2083]', 'Denominator', '[1 1.71]');
    add_block('simulink/Signal Routing/Mux',         [mdl_sat '/Mux'],             'Position', [420 82 425 128],  'Inputs', '2');
    add_block('simulink/Sinks/Scope',                [mdl_sat '/Scope'],           'Position', [485 88 520 122]);
    add_block('simulink/Sinks/To Workspace',         [mdl_sat '/y_out'],           'Position', [475 150 535 178], 'VariableName', 'y_sat', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',              [mdl_sat '/Clock'],           'Position', [315 205 345 235]);
    add_block('simulink/Sinks/To Workspace',         [mdl_sat '/t_out'],           'Position', [475 206 535 234], 'VariableName', 't_sat', 'SaveFormat', 'Array');

    add_line(mdl_sat, 'Step 10V/1',        'Saturation/1',      'autorouting', 'on');
    add_line(mdl_sat, 'Saturation/1',      'Motor Nonlinear/1', 'autorouting', 'on');
    add_line(mdl_sat, 'Step 10V/1',        'Motor Linear/1',    'autorouting', 'on');
    add_line(mdl_sat, 'Motor Nonlinear/1', 'Mux/1',             'autorouting', 'on');
    add_line(mdl_sat, 'Motor Linear/1',    'Mux/2',             'autorouting', 'on');
    add_line(mdl_sat, 'Mux/1',             'Scope/1',           'autorouting', 'on');
    add_line(mdl_sat, 'Mux/1',             'y_out/1',           'autorouting', 'on');
    add_line(mdl_sat, 'Clock/1',           't_out/1',           'autorouting', 'on');

    save_system(mdl_sat, fullfile(paths.models, [mdl_sat '.slx']));
    export_slx_diagram(mdl_sat, fullfile(paths.diagrams, 'diag_tut3_saturation.png'));

    o_sat = sim(mdl_sat, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    t_sat = get_sig(o_sat, 't_sat');
    Y_sat = get_sig(o_sat, 'y_sat');
    y_sat_nl = Y_sat(:, 1); y_sat_lin = Y_sat(:, 2);
    close_system(mdl_sat, 0);

    %% 2. Motor Dead Zone Model (Sine Amp=5, Freq=1 rad/s, Dead Zone [-2, +2])
    mdl_dz = 'mdl_tut3_deadzone';
    if bdIsLoaded(mdl_dz), close_system(mdl_dz, 0); end
    new_system(mdl_dz); load_system(mdl_dz);
    set_param(mdl_dz, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');
    assignin('base', 'A_dz', 5.0);

    add_block('simulink/Sources/Sine Wave',         [mdl_dz '/Sine Wave'],       'Position', [25 85 65 115],    'Amplitude', 'A_dz', 'Frequency', '1');
    add_block('simulink/Discontinuities/Dead Zone', [mdl_dz '/Dead Zone'],       'Position', [125 45 165 75],   'LowerValue', '-2', 'UpperValue', '2');
    add_block('simulink/Continuous/Transfer Fcn',   [mdl_dz '/Motor Nonlinear'], 'Position', [220 37 325 83],   'Numerator', '[0.2083]', 'Denominator', '[1 1.71]');
    add_block('simulink/Continuous/Integrator',     [mdl_dz '/Integrator NL'],   'Position', [375 45 410 75],   'InitialCondition', '0');
    add_block('simulink/Continuous/Transfer Fcn',   [mdl_dz '/Motor Linear'],    'Position', [220 122 325 168], 'Numerator', '[0.2083]', 'Denominator', '[1 1.71]');
    add_block('simulink/Continuous/Integrator',     [mdl_dz '/Integrator Lin'],  'Position', [375 130 410 160], 'InitialCondition', '0');
    add_block('simulink/Signal Routing/Mux',        [mdl_dz '/Mux'],             'Position', [470 82 475 128],  'Inputs', '2');
    add_block('simulink/Sinks/Scope',               [mdl_dz '/Scope'],           'Position', [535 88 570 122]);
    add_block('simulink/Sinks/To Workspace',        [mdl_dz '/y_out'],           'Position', [525 150 585 178], 'VariableName', 'y_dz',  'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',        [mdl_dz '/u_dz_out'],        'Position', [220 -28 280 0],   'VariableName', 'u_dz',  'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',             [mdl_dz '/Clock'],           'Position', [375 205 405 235]);
    add_block('simulink/Sinks/To Workspace',        [mdl_dz '/t_out'],           'Position', [525 206 585 234], 'VariableName', 't_dz',  'SaveFormat', 'Array');

    add_line(mdl_dz, 'Sine Wave/1',       'Dead Zone/1',       'autorouting', 'on');
    add_line(mdl_dz, 'Dead Zone/1',       'Motor Nonlinear/1', 'autorouting', 'on');
    add_line(mdl_dz, 'Dead Zone/1',       'u_dz_out/1',        'autorouting', 'on');
    add_line(mdl_dz, 'Motor Nonlinear/1', 'Integrator NL/1',   'autorouting', 'on');
    add_line(mdl_dz, 'Sine Wave/1',       'Motor Linear/1',    'autorouting', 'on');
    add_line(mdl_dz, 'Motor Linear/1',    'Integrator Lin/1',  'autorouting', 'on');
    add_line(mdl_dz, 'Integrator NL/1',   'Mux/1',             'autorouting', 'on');
    add_line(mdl_dz, 'Integrator Lin/1',  'Mux/2',             'autorouting', 'on');
    add_line(mdl_dz, 'Mux/1',             'Scope/1',           'autorouting', 'on');
    add_line(mdl_dz, 'Mux/1',             'y_out/1',           'autorouting', 'on');
    add_line(mdl_dz, 'Clock/1',           't_out/1',           'autorouting', 'on');

    save_system(mdl_dz, fullfile(paths.models, [mdl_dz '.slx']));
    export_slx_diagram(mdl_dz, fullfile(paths.diagrams, 'diag_tut3_deadzone.png'));

    o_dz = sim(mdl_dz, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t_dz = get_sig(o_dz, 't_dz');
    Y_dz = get_sig(o_dz, 'y_dz');
    u_dz_eff = get_sig(o_dz, 'u_dz');
    y_dz_nl = Y_dz(:, 1); y_dz_lin = Y_dz(:, 2);

    %% 3. Backlash in Gears Model (Deadband width = 0.15, A=1 [Fig.3] & A=5 [p.8/11 text])
    mdl_bl = 'mdl_tut3_backlash';
    if bdIsLoaded(mdl_bl), close_system(mdl_bl, 0); end
    new_system(mdl_bl); load_system(mdl_bl);
    set_param(mdl_bl, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');
    assignin('base', 'A_bl', 1.0);

    add_block('simulink/Sources/Sine Wave',        [mdl_bl '/Sine Wave'],       'Position', [25 85 65 115],    'Amplitude', 'A_bl', 'Frequency', '1');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl_bl '/Motor Nonlinear'], 'Position', [130 37 235 83],   'Numerator', '[0.2083]', 'Denominator', '[1 1.71]');
    add_block('simulink/Continuous/Integrator',    [mdl_bl '/Integrator NL'],   'Position', [280 45 315 75],   'InitialCondition', '0');
    add_block('simulink/Discontinuities/Backlash', [mdl_bl '/Backlash'],        'Position', [360 45 400 75],   'BacklashWidth', '0.15', 'InitialOutput', '0');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl_bl '/Motor Linear'],    'Position', [130 122 235 168], 'Numerator', '[0.2083]', 'Denominator', '[1 1.71]');
    add_block('simulink/Continuous/Integrator',    [mdl_bl '/Integrator Lin'],  'Position', [280 130 315 160], 'InitialCondition', '0');
    add_block('simulink/Signal Routing/Mux',       [mdl_bl '/Mux'],             'Position', [460 82 465 128],  'Inputs', '2');
    add_block('simulink/Sinks/Scope',              [mdl_bl '/Scope'],           'Position', [525 88 560 122]);
    add_block('simulink/Sinks/To Workspace',       [mdl_bl '/y_out'],           'Position', [515 150 575 178], 'VariableName', 'y_bl', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',            [mdl_bl '/Clock'],           'Position', [360 205 390 235]);
    add_block('simulink/Sinks/To Workspace',       [mdl_bl '/t_out'],           'Position', [515 206 575 234], 'VariableName', 't_bl', 'SaveFormat', 'Array');

    add_line(mdl_bl, 'Sine Wave/1',       'Motor Nonlinear/1', 'autorouting', 'on');
    add_line(mdl_bl, 'Motor Nonlinear/1', 'Integrator NL/1',   'autorouting', 'on');
    add_line(mdl_bl, 'Integrator NL/1',   'Backlash/1',        'autorouting', 'on');
    add_line(mdl_bl, 'Sine Wave/1',       'Motor Linear/1',    'autorouting', 'on');
    add_line(mdl_bl, 'Motor Linear/1',    'Integrator Lin/1',  'autorouting', 'on');
    add_line(mdl_bl, 'Backlash/1',        'Mux/1',             'autorouting', 'on');
    add_line(mdl_bl, 'Integrator Lin/1',  'Mux/2',             'autorouting', 'on');
    add_line(mdl_bl, 'Mux/1',             'Scope/1',           'autorouting', 'on');
    add_line(mdl_bl, 'Mux/1',             'y_out/1',           'autorouting', 'on');
    add_line(mdl_bl, 'Clock/1',           't_out/1',           'autorouting', 'on');

    save_system(mdl_bl, fullfile(paths.models, [mdl_bl '.slx']));
    export_slx_diagram(mdl_bl, fullfile(paths.diagrams, 'diag_tut3_backlash.png'));

    % Run A = 1 (matching p.13 Figure 3 & p.8 Figure 6)
    assignin('base', 'A_bl', 1.0);
    o_bl1 = sim(mdl_bl, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t_bl1 = get_sig(o_bl1, 't_bl'); Y_bl1 = get_sig(o_bl1, 'y_bl');
    y_bl1_nl = Y_bl1(:, 1); y_bl1_lin = Y_bl1(:, 2);

    % Run A = 5 (matching p.8 & p.11 narrative text)
    assignin('base', 'A_bl', 5.0);
    o_bl5 = sim(mdl_bl, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t_bl5 = get_sig(o_bl5, 't_bl'); Y_bl5 = get_sig(o_bl5, 'y_bl');
    y_bl5_nl = Y_bl5(:, 1); y_bl5_lin = Y_bl5(:, 2);

    %% 4. Main-Body Plots (3 Dedicated Clean Multi-Panel Figures)
    % Figure 1: Amplifier Saturation
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [t_sat; flipud(t_sat)], [y_sat_nl; flipud(y_sat_lin)], C.fill_red, 'EdgeColor', 'none', 'FaceAlpha', 0.35, 'DisplayName', 'Velocity Loss due to Saturation');
    plot(ax1, t_sat, y_sat_lin, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', sprintf('Linear (\\omega_{ss} = %.4f rad/s)', y_sat_lin(end)));
    plot(ax1, t_sat, y_sat_nl,  '--', 'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', sprintf('Saturated \\pm5 V (\\omega_{ss} = %.4f rad/s)', y_sat_nl(end)));
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Load Angular Velocity \omega_o (rad/s)');
    xlim(ax1, [0 10]); ylim(ax1, [-0.05 1.38]);
    title(ax1, '(a) Step Response (10 V Input, \pm5 V Saturation)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    u_vec = linspace(-12, 12, 500);
    u_sat_vec = min(max(u_vec, -5), 5);
    fill(ax2, [-5 5 5 -5], [-12 -12 12 12], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.35, 'DisplayName', 'Linear Region |u| \leq 5 V');
    plot(ax2, u_vec, u_vec,     ':',  'Color', C.slate,   'LineWidth', 1.3, 'DisplayName', 'Ideal Unity Amplifier');
    plot(ax2, u_vec, u_sat_vec, '-',  'Color', C.crimson, 'LineWidth', 1.9, 'DisplayName', 'Saturating Amplifier (\pm5 V)');
    plot(ax2, 10, 5, 'o', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'MarkerSize', 6, 'DisplayName', 'Operating Point (10 V \rightarrow 5 V)');
    xlabel(ax2, 'Amplifier Input e_a (V)'); ylabel(ax2, 'Amplifier Output u_{sat} (V)');
    xlim(ax2, [-12 12]); ylim(ax2, [-12 12]);
    title(ax2, '(b) Static Saturation Transfer Characteristic', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.8);
    save_pub_fig(fig1, fullfile(paths.plots, 'fig_tut3_saturation.png'));

    % Figure 2: Motor Dead Zone
    fig2 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, t_dz, y_dz_lin, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', sprintf('Linear (peak = %.3f rad)', max(y_dz_lin)));
    plot(ax1, t_dz, y_dz_nl,  '--', 'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', sprintf('Dead Zone [-2, +2] (peak = %.3f rad)', max(y_dz_nl)));
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Shaft Angular Position \theta_o (rad)');
    xlim(ax1, [0 15]); ylim(ax1, [-0.1 1.45]);
    title(ax1, '(a) Angular Position Response (A = 5, \omega = 1 rad/s)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    u_in_dz = 5 * sin(t_dz);
    fill(ax2, [0 15 15 0], [-2 -2 2 2], C.fill_amber, 'EdgeColor', 'none', 'FaceAlpha', 0.45, 'DisplayName', 'Deadband [-2, +2] V');
    plot(ax2, t_dz, u_in_dz,  ':',  'Color', C.slate,   'LineWidth', 1.3, 'DisplayName', 'Sinusoidal Input 5 sin(t)');
    plot(ax2, t_dz, u_dz_eff, '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Effective Drive After Dead Zone');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Voltage (V)');
    xlim(ax2, [0 15]); ylim(ax2, [-6 6]);
    title(ax2, '(b) Deadband Signal Clipping & Activation Delay', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.8);
    save_pub_fig(fig2, fullfile(paths.plots, 'fig_tut3_deadzone.png'));

    % Figure 3: Gear Backlash (reconciling A=1 Fig.3 and A=5 text + hysteresis loop)
    fig3 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, t_bl1, y_bl1_lin, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Linear (A = 1, Fig. 3)');
    plot(ax1, t_bl1, y_bl1_nl,  '--', 'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Backlash 0.15 rad (A = 1)');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Output Angle \theta_o (rad)');
    xlim(ax1, [0 15]); ylim(ax1, [-0.02 0.28]);
    title(ax1, '(a) Backlash Response (A = 1, Deadband = 0.15 rad)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    ax2 = nexttile; hold(ax2, 'on');
    idx_cyc = t_bl1 >= 1.5;
    plot(ax2, y_bl1_lin(idx_cyc), y_bl1_lin(idx_cyc), ':', 'Color', C.slate, 'LineWidth', 1.2, 'DisplayName', 'Ideal No-Backlash Line');
    plot(ax2, y_bl1_lin(idx_cyc), y_bl1_nl(idx_cyc),  '-', 'Color', C.crimson, 'LineWidth', 1.8, 'DisplayName', 'Gear Hysteresis Loop (A = 1)');
    xlabel(ax2, 'Motor-Side Angle \theta_{in} (rad)'); ylabel(ax2, 'Load-Side Angle \theta_{out} (rad)');
    xlim(ax2, [0 0.26]); ylim(ax2, [-0.01 0.24]);
    title(ax2, '(b) Hysteresis Loop Showing 0.15 rad Gear Play', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 8);
    save_pub_fig(fig3, fullfile(paths.plots, 'fig_tut3_backlash.png'));

    % Figure 4 (Extra Main-Body Figure): Amplitude Reconciliation (A=1 vs A=5) & Unified I/O Comparison
    fig4 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, t_bl5, y_bl5_lin, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Linear (A = 5, p.8/p.11 text)');
    plot(ax1, t_bl5, y_bl5_nl,  '--', 'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Backlash 0.15 rad (A = 5)');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Output Angle \theta_o (rad)');
    xlim(ax1, [0 15]); ylim(ax1, [-0.08 1.38]);
    title(ax1, '(a) Backlash Under Large Input (A = 5 vs. A = 1)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    x_io = linspace(-6, 6, 400);
    y_sat_io = min(max(x_io, -5), 5) / 5;
    y_dz_io  = (sign(x_io) .* max(abs(x_io) - 2, 0)) / 4;
    plot(ax2, x_io, x_io/6,   ':',  'Color', C.slate,   'LineWidth', 1.2, 'DisplayName', 'Ideal Linear');
    plot(ax2, x_io, y_sat_io, '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', 'Saturation (\pm5 V, norm.)');
    plot(ax2, x_io, y_dz_io,  '--', 'Color', C.teal,    'LineWidth', 1.6, 'DisplayName', 'Dead Zone ([-2, +2] V, norm.)');
    % Overlay normalized backlash loop
    idx_c5 = t_bl5 >= 1.5;
    x_bl_n = (y_bl5_lin(idx_c5) - mean(y_bl5_lin(idx_c5))) * 10;
    y_bl_n = (y_bl5_nl(idx_c5)  - mean(y_bl5_nl(idx_c5)))  * 1.6;
    plot(ax2, x_bl_n, y_bl_n, '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Backlash Loop (scaled)');
    xlabel(ax2, 'Input Variable (V / scaled angle)'); ylabel(ax2, 'Normalized Output');
    xlim(ax2, [-6 6]); ylim(ax2, [-1.25 1.25]);
    title(ax2, '(b) Unified Nonlinear I/O Transfer Characteristics', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.5);
    save_pub_fig(fig4, fullfile(paths.plots, 'fig_tut3_amplitude_comparison.png'));

    %% 5. Appendix B Extensions: Amplitude Sweep, FFT Harmonics & Closed-Loop PI Anti-Windup
    amps_dz = [2.2, 3.0, 4.0, 5.0, 7.5, 10.0];
    ratio_dz = zeros(size(amps_dz));
    for k = 1:numel(amps_dz)
        assignin('base', 'A_dz', amps_dz(k));
        oo = sim(mdl_dz, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.01');
        Y = get_sig(oo, 'y_dz');
        ratio_dz(k) = max(Y(:,1)) / max(Y(:,2));
    end
    assignin('base', 'A_dz', 5.0);
    close_system(mdl_dz, 0);

    amps_bl = [0.6, 1.0, 2.0, 3.5, 5.0, 8.0];
    ratio_bl = zeros(size(amps_bl));
    for k = 1:numel(amps_bl)
        assignin('base', 'A_bl', amps_bl(k));
        oo = sim(mdl_bl, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.01');
        Y = get_sig(oo, 'y_bl');
        ratio_bl(k) = (max(Y(:,1)) - min(Y(:,1))) / (max(Y(:,2)) - min(Y(:,2)));
    end
    assignin('base', 'A_bl', 1.0);
    save_system(mdl_bl, fullfile(paths.models, [mdl_bl '.slx']));
    close_system(mdl_bl, 0);

    % FFT Harmonic Distortion on Dead-Zone Effective Drive Signal (steady cycles)
    t_fft = linspace(0, 8*pi, 4096)';
    u_raw_fft = 5 * sin(t_fft);
    u_dz_fft  = sign(u_raw_fft) .* max(abs(u_raw_fft) - 2, 0);
    Fs = 1 / (t_fft(2) - t_fft(1));
    U_spec = abs(fft(u_dz_fft)) / (numel(t_fft)/2);
    freqs_rad = (0:numel(t_fft)/2-1) * (2*pi*Fs / numel(t_fft));

    % Closed-Loop PI + Saturation Windup vs Back-Calculation Anti-Windup (referencing p.5 of Motor-Gear Nonlinearities!)
    mdl_aw = 'mdl_tut3_antiwindup';
    if bdIsLoaded(mdl_aw), close_system(mdl_aw, 0); end
    new_system(mdl_aw); load_system(mdl_aw);
    set_param(mdl_aw, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');

    assignin('base', 'Kp_aw', 18.0);
    assignin('base', 'Ki_aw', 15.0);
    assignin('base', 'Kb_aw', 0.0);    % Back-calculation anti-windup gain (0 = windup, >0 = anti-windup)
    assignin('base', 'sat_aw', 5.0);

    add_block('simulink/Sources/Step',               [mdl_aw '/Ref Angle'],  'Position', [20 95 55 125],    'Time', '0.5', 'Before', '0', 'After', '2.0');
    add_block('simulink/Math Operations/Sum',        [mdl_aw '/ErrSum'],     'Position', [95 100 117 122],  'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',       [mdl_aw '/Kp'],         'Position', [175 40 220 72],   'Gain', 'Kp_aw', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',       [mdl_aw '/Ki'],         'Position', [165 120 210 152], 'Gain', 'Ki_aw', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',        [mdl_aw '/IntSum'],     'Position', [245 125 267 147], 'IconShape', 'round', 'Inputs', '|++');
    add_block('simulink/Continuous/Integrator',      [mdl_aw '/Integrator'], 'Position', [300 120 335 150], 'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',        [mdl_aw '/CtrlSum'],    'Position', [370 85 392 125],  'IconShape', 'rectangular', 'Inputs', '++');
    add_block('simulink/Discontinuities/Saturation', [mdl_aw '/Saturation'], 'Position', [435 90 475 120],  'UpperLimit', 'sat_aw', 'LowerLimit', '-sat_aw', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',        [mdl_aw '/AwDiff'],     'Position', [445 170 467 192], 'Orientation', 'left', 'IconShape', 'round', 'Inputs', '-+|');
    add_block('simulink/Math Operations/Gain',       [mdl_aw '/Kb'],         'Position', [315 166 365 196], 'Orientation', 'left', 'Gain', 'Kb_aw');
    add_block('simulink/Continuous/Transfer Fcn',    [mdl_aw '/Motor'],      'Position', [525 82 625 128],  'Numerator', '[0.2083]', 'Denominator', '[1 1.71]', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',      [mdl_aw '/Shaft Int'],  'Position', [665 90 700 120],  'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/To Workspace',         [mdl_aw '/y_out'],      'Position', [755 91 815 119],  'VariableName', 'y_aw', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',         [mdl_aw '/u_out'],      'Position', [755 20 815 48],   'VariableName', 'u_aw', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',         [mdl_aw '/xint_out'],   'Position', [390 15 450 43],   'VariableName', 'xi_aw','SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',              [mdl_aw '/Clock'],      'Position', [580 260 610 290]);
    add_block('simulink/Sinks/To Workspace',         [mdl_aw '/t_out'],      'Position', [755 261 815 289], 'VariableName', 't_aw', 'SaveFormat', 'Array');

    add_line(mdl_aw, 'Ref Angle/1',  'ErrSum/1',     'autorouting', 'on');
    add_line(mdl_aw, 'ErrSum/1',     'Kp/1',         'autorouting', 'on');
    add_line(mdl_aw, 'ErrSum/1',     'Ki/1',         'autorouting', 'on');
    add_line(mdl_aw, 'Ki/1',         'IntSum/1',     'autorouting', 'on');
    add_line(mdl_aw, 'Kb/1',         'IntSum/2',     'autorouting', 'on');
    add_line(mdl_aw, 'IntSum/1',     'Integrator/1', 'autorouting', 'on');
    add_line(mdl_aw, 'Kp/1',         'CtrlSum/1',    'autorouting', 'on');
    add_line(mdl_aw, 'Integrator/1', 'CtrlSum/2',    'autorouting', 'on');
    add_line(mdl_aw, 'Integrator/1', 'xint_out/1',   'autorouting', 'on');
    add_line(mdl_aw, 'CtrlSum/1',    'Saturation/1', 'autorouting', 'on');
    add_line(mdl_aw, 'CtrlSum/1',    'AwDiff/1',     'autorouting', 'on');
    add_line(mdl_aw, 'Saturation/1', 'AwDiff/2',     'autorouting', 'on');
    add_line(mdl_aw, 'AwDiff/1',     'Kb/1',         'autorouting', 'on');
    add_line(mdl_aw, 'Saturation/1', 'Motor/1',      'autorouting', 'on');
    add_line(mdl_aw, 'Saturation/1', 'u_out/1',      'autorouting', 'on');
    add_line(mdl_aw, 'Motor/1',      'Shaft Int/1',  'autorouting', 'on');
    add_line(mdl_aw, 'Shaft Int/1',  'y_out/1',      'autorouting', 'on');
    % Clean non-crossing outer feedback path along y = 235
    add_feedback_line(mdl_aw, 'Shaft Int/1', 'ErrSum/2', 235, 22, 0);
    add_line(mdl_aw, 'Clock/1',      't_out/1',      'autorouting', 'on');

    save_system(mdl_aw, fullfile(paths.models, [mdl_aw '.slx']));
    export_slx_diagram(mdl_aw, fullfile(paths.diagrams, 'diag_tut3_antiwindup.png'));

    % Run 1: Unconstrained Linear PI
    assignin('base', 'sat_aw', 1e4); assignin('base', 'Kb_aw', 0.0);
    o_aw_lin = sim(mdl_aw, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    % Run 2: Saturated +/-5V without Anti-Windup (Windup!)
    assignin('base', 'sat_aw', 5.0); assignin('base', 'Kb_aw', 0.0);
    o_aw_wu  = sim(mdl_aw, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    % Run 3: Saturated +/-5V with Back-Calculation Anti-Windup (Kb = 3.0)
    assignin('base', 'sat_aw', 5.0); assignin('base', 'Kb_aw', 3.0);
    o_aw_aw  = sim(mdl_aw, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    save_system(mdl_aw, fullfile(paths.models, [mdl_aw '.slx']));
    close_system(mdl_aw, 0);

    % Plot Extended Analysis Figure: Motor-Gear Nonlinearities
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, amps_dz, ratio_dz*100, '-o', 'Color', C.navy,    'MarkerFaceColor', C.navy,    'LineWidth', 1.6, 'DisplayName', 'Dead Zone [-2, +2]');
    plot(ax1, amps_bl, ratio_bl*100, '-s', 'Color', C.crimson, 'MarkerFaceColor', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Backlash (0.15 rad)');
    xlabel(ax1, 'Sinusoidal Input Amplitude A (V)'); ylabel(ax1, 'Output Retention Ratio (%)');
    ylim(ax1, [0 105]);
    title(ax1, '(a) Amplitude-Dependent Attenuation (A = 1 vs 5)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    ax2 = nexttile; hold(ax2, 'on');
    harm_idx = freqs_rad <= 9.5;
    stem(ax2, freqs_rad(harm_idx), U_spec(harm_idx), 'Color', C.teal, 'MarkerFaceColor', C.teal, 'LineWidth', 1.3, 'MarkerSize', 4);
    xlabel(ax2, 'Angular Frequency \omega (rad/s)'); ylabel(ax2, 'Spectral Amplitude (V)');
    xlim(ax2, [0 9.5]);
    title(ax2, '(b) Odd-Harmonic Distortion of Dead-Zone Output', 'FontWeight', 'bold');

    ax3 = nexttile; hold(ax3, 'on');
    t_l = get_sig(o_aw_lin,'t_aw'); y_l = get_sig(o_aw_lin,'y_aw');
    t_w = get_sig(o_aw_wu, 't_aw'); y_w = get_sig(o_aw_wu, 'y_aw');
    t_a = get_sig(o_aw_aw, 't_aw'); y_a = get_sig(o_aw_aw, 'y_aw');
    plot(ax3, [0 0.5 0.5 10], [0 0 2 2], ':', 'Color', C.slate, 'LineWidth', 1.0, 'DisplayName', 'Reference (2 rad)');
    plot(ax3, t_l, y_l, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'Linear PI (Unconstrained)');
    plot(ax3, t_w, y_w, '--', 'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Saturated PI (Windup)');
    plot(ax3, t_a, y_a, '-',  'Color', C.green,   'LineWidth', 1.6, 'DisplayName', 'Saturated PI + Anti-Windup');
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, 'Shaft Angle \theta_o (rad)');
    xlim(ax3, [0 10]); ylim(ax3, [-0.1 4.15]);
    title(ax3, '(c) Closed-Loop PI Windup vs. Anti-Windup (\pm5 V)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.3);

    ax4 = nexttile; hold(ax4, 'on');
    xi_w = get_sig(o_aw_wu, 'xi_aw'); xi_a = get_sig(o_aw_aw, 'xi_aw');
    u_w  = get_sig(o_aw_wu, 'u_aw');  u_a  = get_sig(o_aw_aw, 'u_aw');
    plot(ax4, t_w, xi_w, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'Integrator State (Windup)');
    plot(ax4, t_a, xi_a, '-',  'Color', C.green,   'LineWidth', 1.6, 'DisplayName', 'Integrator State (Anti-Windup)');
    plot(ax4, t_a, u_a,  ':',  'Color', C.navy,    'LineWidth', 1.3, 'DisplayName', 'Saturated Control u_{sat}(t)');
    yline(ax4, 5, '-.', 'Color', C.slate, 'LineWidth', 0.9, 'DisplayName', 'Saturation Limit (+5 V)');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, 'Control / Integrator Signal (V)');
    xlim(ax4, [0 10]);
    title(ax4, '(d) Integrator Windup Clamping Mechanism', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.3);

    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_tut3_extensions.png'));

    %% Save Verified Metrics
    i_wu = stepinfo(y_w(t_w >= 0.5), t_w(t_w >= 0.5) - 0.5, 2.0);
    i_aw = stepinfo(y_a(t_a >= 0.5), t_a(t_a >= 0.5) - 0.5, 2.0);
    metrics.sat_lin_ss         = y_sat_lin(end);
    metrics.sat_nl_ss          = y_sat_nl(end);
    metrics.sat_ratio          = y_sat_nl(end) / y_sat_lin(end);
    metrics.dz_lin_peak        = max(y_dz_lin);
    metrics.dz_nl_peak         = max(y_dz_nl);
    metrics.dz_attenuation_pct = (1 - max(y_dz_nl)/max(y_dz_lin)) * 100;
    metrics.bl_A1_lin_peak     = max(y_bl1_lin);
    metrics.bl_A1_nl_peak      = max(y_bl1_nl);
    metrics.bl_A1_drop_pct     = (1 - (max(y_bl1_nl)-min(y_bl1_nl))/(max(y_bl1_lin)-min(y_bl1_lin))) * 100;
    metrics.bl_A5_lin_peak     = max(y_bl5_lin);
    metrics.bl_A5_nl_peak      = max(y_bl5_nl);
    metrics.bl_A5_drop_pct     = (1 - (max(y_bl5_nl)-min(y_bl5_nl))/(max(y_bl5_lin)-min(y_bl5_lin))) * 100;
    metrics.aw_windup_os_pct   = i_wu.Overshoot;
    metrics.aw_windup_ts_s     = i_wu.SettlingTime;
    metrics.aw_clamped_os_pct  = i_aw.Overshoot;
    metrics.aw_clamped_ts_s    = i_aw.SettlingTime;
    fprintf('  Done! Sat ratio=%.4f | DZ peak %.3f->%.3f (-%.1f%%) | BL(A=1) peak %.3f->%.3f | AW OS %.1f%%->%.1f%%\n', ...
        metrics.sat_ratio, metrics.dz_lin_peak, metrics.dz_nl_peak, metrics.dz_attenuation_pct, ...
        metrics.bl_A1_lin_peak, metrics.bl_A1_nl_peak, metrics.aw_windup_os_pct, metrics.aw_clamped_os_pct);
end
