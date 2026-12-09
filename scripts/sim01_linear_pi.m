function metrics = sim01_linear_pi(paths, C)
% SIM01_LINEAR_PI  Baseline Simulink Fundamentals
% Covers: (1) Open-loop 2nd-order step & simulation time window adjustment;
% (2) Closed-loop PI control with MATLAB workspace variables (K = 2.5 vs 5);
% (3) Signal exchange via Clock + To Workspace;
% (4) Linearization / model extraction via linmod & ss2tf.

    fprintf('\n=== Running Simulink Fundamentals ===\n');
    metrics = struct();

    %% 1. Open-Loop Simple Model (1/(s^2+2s+1) and fast 1/(s^2+20s+400))
    mdl1 = 'mdl_ch2_openloop';
    if bdIsLoaded(mdl1), close_system(mdl1, 0); end
    new_system(mdl1); load_system(mdl1);
    set_param(mdl1, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-6', 'AbsTol', '1e-8');

    add_block('simulink/Sources/Step',             [mdl1 '/Step'],     'Position', [40 60 80 90],  'Time', '1', 'Before', '0', 'After', '1');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl1 '/Plant'],    'Position', [150 52 260 98],'Numerator', '[1]', 'Denominator', '[1 2 1]');
    add_block('simulink/Sinks/Scope',              [mdl1 '/Scope'],    'Position', [350 40 385 75]);
    add_block('simulink/Sinks/To Workspace',       [mdl1 '/y_out'],    'Position', [340 100 400 128],'VariableName', 'y', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',            [mdl1 '/Clock'],    'Position', [180 155 210 185]);
    add_block('simulink/Sinks/To Workspace',       [mdl1 '/t_out'],    'Position', [340 156 400 184],'VariableName', 't', 'SaveFormat', 'Array');

    add_line(mdl1, 'Step/1',  'Plant/1',  'autorouting', 'on');
    add_line(mdl1, 'Plant/1', 'Scope/1',  'autorouting', 'on');
    add_line(mdl1, 'Plant/1', 'y_out/1',  'autorouting', 'on');
    add_line(mdl1, 'Clock/1', 't_out/1',  'autorouting', 'on');

    save_system(mdl1, fullfile(paths.models, [mdl1 '.slx']));
    export_slx_diagram(mdl1, fullfile(paths.diagrams, 'diag_ch2_openloop.png'));

    % Run Case 1a: 1/(s^2+2s+1), t in [0, 10]
    out1a = sim(mdl1, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.02');
    t1a = get_sig(out1a, 't'); y1a = get_sig(out1a, 'y');

    % Run Case 1b: 1/(s^2+20s+400), t in [0.8, 2.0] (reference window refinement)
    set_param([mdl1 '/Plant'], 'Denominator', '[1 20 400]');
    out1b = sim(mdl1, 'StartTime', '0.8', 'StopTime', '2.0', 'MaxStep', '0.002');
    t1b = get_sig(out1b, 't'); y1b = get_sig(out1b, 'y');
    % Restore nominal denominator before saving
    set_param([mdl1 '/Plant'], 'Denominator', '[1 2 1]');
    save_system(mdl1, fullfile(paths.models, [mdl1 '.slx']));
    close_system(mdl1, 0);

    %% 2. Closed-Loop PI Control with MATLAB Variables & To Workspace
    mdl2 = 'mdl_ch2_closedloop_pi';
    if bdIsLoaded(mdl2), close_system(mdl2, 0); end
    new_system(mdl2); load_system(mdl2);
    set_param(mdl2, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-6', 'AbsTol', '1e-8');

    assignin('base', 'K_tut', 2.5);
    assignin('base', 'num_pi', [1 2]);
    assignin('base', 'den_pi', [1 0]);

    add_block('simulink/Sources/Step',             [mdl2 '/Step'],          'Position', [30 105 65 135],  'Time', '1', 'Before', '0', 'After', '1');
    add_block('simulink/Math Operations/Sum',      [mdl2 '/Sum'],           'Position', [120 110 140 130],'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',     [mdl2 '/Gain'],          'Position', [190 102 240 138],'Gain', 'K_tut');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl2 '/PI Controller'], 'Position', [290 97 385 143], 'Numerator', 'num_pi', 'Denominator', 'den_pi', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl2 '/Plant'],         'Position', [450 97 555 143], 'Numerator', '[1]', 'Denominator', '[1 2 4]', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/Scope',              [mdl2 '/Scope'],         'Position', [640 102 675 138]);
    add_block('simulink/Sinks/To Workspace',       [mdl2 '/control'],       'Position', [465 15 525 43],  'VariableName', 'u', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',       [mdl2 '/output'],        'Position', [630 15 690 43],  'VariableName', 'y', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',            [mdl2 '/Clock'],         'Position', [465 190 495 220]);
    add_block('simulink/Sinks/To Workspace',       [mdl2 '/time'],          'Position', [630 191 690 219],'VariableName', 't', 'SaveFormat', 'Array');

    h1 = add_line(mdl2, 'Step/1',          'Sum/1',           'autorouting', 'on'); set_param(h1, 'Name', 'r');
    h2 = add_line(mdl2, 'Sum/1',           'Gain/1',          'autorouting', 'on'); set_param(h2, 'Name', 'e');
    add_line(mdl2, 'Gain/1',          'PI Controller/1', 'autorouting', 'on');
    h3 = add_line(mdl2, 'PI Controller/1', 'Plant/1',         'autorouting', 'on'); set_param(h3, 'Name', 'u');
    add_line(mdl2, 'PI Controller/1', 'control/1',       'autorouting', 'on');
    h4 = add_line(mdl2, 'Plant/1',         'Scope/1',         'autorouting', 'on'); set_param(h4, 'Name', 'y');
    add_line(mdl2, 'Plant/1',         'output/1',        'autorouting', 'on');
    add_feedback_line(mdl2, 'Plant/1', 'Sum/2', 168, 22, 0);
    add_line(mdl2, 'Clock/1',         'time/1',          'autorouting', 'on');

    save_system(mdl2, fullfile(paths.models, [mdl2 '.slx']));
    export_slx_diagram(mdl2, fullfile(paths.diagrams, 'diag_ch2_closedloop_pi.png'));

    % Run K = 2.5
    assignin('base', 'K_tut', 2.5);
    out2a = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.01');
    t2a = get_sig(out2a, 't'); y2a = get_sig(out2a, 'y'); u2a = get_sig(out2a, 'u');

    % Run K = 5.0
    assignin('base', 'K_tut', 5.0);
    out2b = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.01');
    t2b = get_sig(out2b, 't'); y2b = get_sig(out2b, 'y'); u2b = get_sig(out2b, 'u');
    close_system(mdl2, 0);

    %% 3. Extracting Linear State-Space & Transfer Function via linmod & ss2tf
    mdl3 = 'mdl_ch2_linmod';
    if bdIsLoaded(mdl3), close_system(mdl3, 0); end
    new_system(mdl3); load_system(mdl3);
    set_param(mdl3, 'ScreenColor', 'white');
    assignin('base', 'K_tut', 5.0);

    add_block('simulink/Sources/In1',              [mdl3 '/r_in'],          'Position', [30 108 60 122]);
    add_block('simulink/Math Operations/Sum',      [mdl3 '/Sum'],           'Position', [120 105 140 125], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',     [mdl3 '/Gain'],          'Position', [190 97 240 133],  'Gain', 'K_tut');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl3 '/PI Controller'], 'Position', [290 92 385 138],  'Numerator', 'num_pi', 'Denominator', 'den_pi', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn',  [mdl3 '/Plant'],         'Position', [450 92 555 138],  'Numerator', '[1]', 'Denominator', '[1 2 4]', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/Out1',               [mdl3 '/y_out'],         'Position', [640 108 670 122]);

    add_line(mdl3, 'r_in/1',          'Sum/1',           'autorouting', 'on');
    add_line(mdl3, 'Sum/1',           'Gain/1',          'autorouting', 'on');
    add_line(mdl3, 'Gain/1',          'PI Controller/1', 'autorouting', 'on');
    add_line(mdl3, 'PI Controller/1', 'Plant/1',         'autorouting', 'on');
    add_line(mdl3, 'Plant/1',         'y_out/1',         'autorouting', 'on');
    add_feedback_line(mdl3, 'Plant/1', 'Sum/2', 168, 22, 0);

    save_system(mdl3, fullfile(paths.models, [mdl3 '.slx']));
    export_slx_diagram(mdl3, fullfile(paths.diagrams, 'diag_ch2_linmod.png'));

    % Extract linmod for both K = 2.5 and K = 5.0 for frequency/pole comparison
    assignin('base', 'K_tut', 2.5);
    [A_cl25, B_cl25, C_cl25, D_cl25] = linmod(mdl3);
    [num_cl25, den_cl25] = ss2tf(A_cl25, B_cl25, C_cl25, D_cl25);
    assignin('base', 'K_tut', 5.0);
    [A_cl, B_cl, C_cl, D_cl] = linmod(mdl3);
    [num_cl, den_cl] = ss2tf(A_cl, B_cl, C_cl, D_cl);
    close_system(mdl3, 0);

    % Analytical step response of extracted closed-loop TF (shifted by t0=1)
    sys_cl = tf(num_cl, den_cl);
    t_uni  = linspace(0, 9, 4501)';
    y_uni  = step(sys_cl, t_uni);
    t_shift = max(t2b - 1.0, 0);
    y_linmod = zeros(size(t2b));
    idx_pos = t2b >= 1.0;
    y_linmod(idx_pos) = interp1(t_uni, y_uni, t_shift(idx_pos), 'pchip');
    max_err_linmod = max(abs(y2b - y_linmod));

    % Step-response metrics (relative to step time t0 = 1; use 20 s horizon for K=5 settling)
    info2a = stepinfo(y2a(t2a >= 1), t2a(t2a >= 1) - 1, 1);
    info2b = stepinfo(sys_cl);
    info1b = stepinfo(y1b(t1b >= 1), t1b(t1b >= 1) - 1, 1/400);

    %% 4. Publication Multi-Panel Plot (Main Body Figure)
    fig = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) Open-loop baseline vs fast plant (window refinement)
    ax1 = nexttile; hold(ax1, 'on');
    yyaxis(ax1, 'left');
    plot(ax1, t1a, y1a, '-', 'Color', C.navy, 'LineWidth', 1.6, 'DisplayName', '1/(s^2+2s+1), t \in [0, 10] s');
    ylabel(ax1, 'Slow Plant Output y_1(t)');
    ax1.YColor = C.navy;
    ylim(ax1, [-0.05 1.12]);
    yyaxis(ax1, 'right');
    plot(ax1, t1b, y1b*1e3, '--', 'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', '1/(s^2+20s+400), zoomed [0.8, 2.0] s');
    ylabel(ax1, 'Fast Plant Output y_2(t) (\times 10^{-3})');
    ax1.YColor = C.crimson;
    ylim(ax1, [-0.2 3.2]);
    xlabel(ax1, 'Time t (s)');
    title(ax1, '(a) Open-Loop Step Responses & Window Refinement', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    % (b) Closed-loop PI output y(t): K=2.5 vs K=5
    ax2 = nexttile; hold(ax2, 'on');
    fill(ax2, [1 10 10 1], [0.98 0.98 1.02 1.02], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.45, 'DisplayName', '\pm2% Settling Band');
    plot(ax2, [0 1 1 10], [0 0 1 1], ':', 'Color', C.slate, 'LineWidth', 1.1, 'DisplayName', 'Reference r(t)');
    plot(ax2, t2a, y2a, '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', 'Simulink (K = 2.5)');
    plot(ax2, t2b, y2b, '--', 'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Simulink (K = 5.0)');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Output y(t)');
    xlim(ax2, [0 10]); ylim(ax2, [-0.05 1.45]);
    title(ax2, '(b) Closed-Loop PI Output y(t) for K = 2.5 vs 5.0', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    % (c) Closed-loop control signal u(t)
    ax3 = nexttile; hold(ax3, 'on');
    plot(ax3, t2a, u2a, '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', 'Control u(t), K = 2.5');
    plot(ax3, t2b, u2b, '--', 'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Control u(t), K = 5.0');
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, 'Control Effort u(t)');
    xlim(ax3, [0 10]); ylim(ax3, [-0.2 7.2]);
    title(ax3, '(c) Manipulated Control Signal u(t)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    % (d) linmod / ss2tf verification vs Simulink (K=5)
    ax4 = nexttile; hold(ax4, 'on');
    yyaxis(ax4, 'left');
    plot(ax4, t2b, y2b,      '-',  'Color', C.navy,   'LineWidth', 1.8, 'DisplayName', 'Simulink (To Workspace)');
    plot(ax4, t2b, y_linmod, '--', 'Color', C.amber,  'LineWidth', 1.4, 'DisplayName', 'linmod + ss2tf step()');
    ylabel(ax4, 'Closed-Loop Output y(t)');
    ax4.YColor = C.navy;
    ylim(ax4, [-0.05 1.45]);
    yyaxis(ax4, 'right');
    err_ch2 = abs(y2b - y_linmod);
    area(ax4, t2b, err_ch2*1e12, 'FaceColor', C.fill_red, 'EdgeColor', C.crimson, 'FaceAlpha', 0.35, 'LineWidth', 0.9, 'DisplayName', '|Error| (\times 10^{-12})');
    ylabel(ax4, 'Abs. Discrepancy (\times 10^{-12})');
    ax4.YColor = C.crimson;
    xlabel(ax4, 'Time t (s)'); xlim(ax4, [0 10]);
    title(ax4, '(d) Model Extraction Verification (K = 5.0)', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(fig, fullfile(paths.plots, 'fig_linear_pi.png'));

    %% 4b. Extra Main-Body Figure: Closed-Loop Bode & Pole-Zero Extracted via linmod
    sys_cl25 = tf(num_cl25, den_cl25);
    w_ch2 = logspace(-1, 1.5, 500);
    [m25, p25] = bode(sys_cl25, w_ch2); m25 = squeeze(m25); p25 = squeeze(p25);
    [m50, p50] = bode(sys_cl,   w_ch2); m50 = squeeze(m50); p50 = squeeze(p50);
    fig2 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    semilogx(ax1, w_ch2, 20*log10(m25), '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', 'K = 2.5 (Peak = ' + string(round(max(20*log10(m25)),2)) + ' dB)');
    semilogx(ax1, w_ch2, 20*log10(m50), '--', 'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'K = 5.0 (Peak = ' + string(round(max(20*log10(m50)),2)) + ' dB)');
    yline(ax1, -3, ':', 'Color', C.slate, 'LineWidth', 1.0, 'DisplayName', '-3 dB Bandwidth');
    set(ax1, 'XScale', 'log');
    xlabel(ax1, 'Frequency \omega (rad/s)'); ylabel(ax1, 'Closed-Loop Magnitude (dB)');
    xlim(ax1, [0.1 30]); ylim(ax1, [-35 12]);
    title(ax1, '(a) Extracted Closed-Loop Bode Magnitude', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    pl25 = pole(sys_cl25); pl50 = pole(sys_cl); zl50 = zero(sys_cl);
    plot(ax2, real(pl25), imag(pl25), 'x', 'Color', C.navy,    'MarkerSize', 9, 'LineWidth', 2.0, 'DisplayName', 'Poles (K = 2.5)');
    plot(ax2, real(pl50), imag(pl50), 's', 'Color', C.crimson, 'MarkerSize', 7, 'LineWidth', 1.7, 'DisplayName', 'Poles (K = 5.0)');
    plot(ax2, real(zl50), imag(zl50), 'o', 'Color', C.teal,    'MarkerSize', 7, 'LineWidth', 1.7, 'DisplayName', 'Closed-Loop Zero (s = -2)');
    xline(ax2, 0, '--', 'Color', C.crimson, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    yline(ax2, 0, ':',  'Color', C.slate,   'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax2, 'Real Axis \sigma (s^{-1})'); ylabel(ax2, 'Imaginary Axis j\omega (rad/s)');
    xlim(ax2, [-2.8 0.4]); ylim(ax2, [-3.6 3.6]);
    title(ax2, '(b) Closed-Loop Pole-Zero Migration (linmod)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.8);
    save_pub_fig(fig2, fullfile(paths.plots, 'fig_ch2_linmod_bode_poles.png'));

    %% 5. Save Verified Metrics
    metrics.fast_plant_overshoot_pct = info1b.Overshoot;
    metrics.fast_plant_settling_s    = info1b.SettlingTime;
    metrics.K2p5_rise_s              = info2a.RiseTime;
    metrics.K2p5_settling_s          = info2a.SettlingTime;
    metrics.K2p5_overshoot_pct       = info2a.Overshoot;
    metrics.K2p5_u_peak              = max(u2a);
    metrics.K5p0_rise_s              = info2b.RiseTime;
    metrics.K5p0_settling_s          = info2b.SettlingTime;
    metrics.K5p0_overshoot_pct       = info2b.Overshoot;
    metrics.K5p0_u_peak              = max(u2b);
    metrics.linmod_numcl             = num_cl;
    metrics.linmod_dencl             = den_cl;
    metrics.linmod_poles             = eig(A_cl).';
    metrics.linmod_max_abs_error     = max_err_linmod;
    fprintf('  Done! K=2.5 OS=%.2f%% Ts=%.3fs | K=5.0 OS=%.2f%% Ts=%.3fs | linmod max err=%.3e\n', ...
        info2a.Overshoot, info2a.SettlingTime, info2b.Overshoot, info2b.SettlingTime, max_err_linmod);
end
