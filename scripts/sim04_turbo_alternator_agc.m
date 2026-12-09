function metrics = sim04_turbo_alternator_agc(paths, C)
% SIM04_TURBO_ALTERNATOR_AGC  Turbo-Alternator AGC (Control Lab, Steps 1-6)
% Governor-controlled non-reheat turbo-alternator frequency control:
%   Fig 1: Primary droop control (no supplementary control)
%   Fig 2: Primary droop + supplementary integral control (AGC)
% Explicitly uses MATLAB CONV, NUM, DEN functions and verifies exact agreement
% with Simulink models. Extension (Appendix B): Ki sweep & pole migration.

    fprintf('\n=== Running Turbo-Alternator AGC: Governor-Controlled Turbo-Alternator ===\n');
    metrics = struct();

    %% 1. Analytical Transfer Functions using MATLAB CONV, NUM, DEN
    den_gov  = [0.08 1];
    den_turb = [0.3  1];
    den_load = [20   1];
    K_load   = 0.06;
    K_droop1 = 833.333;   % Fig 1 feedback gain
    K_droop2 = 833.33;    % Fig 2 printed feedback gain (nearly identical)
    K_sec    = 500;       % Secondary frequency bias gain
    K_int    = 2;         % Integral gain magnitude (-2/s into '+' port => -2/s feedback)

    % Open-loop denominator: (0.08s+1)(0.3s+1)(20s+1)
    den_gt  = conv(den_gov, den_turb);
    den_ol  = conv(den_gt, den_load);

    % Fig 1 (Primary Control): T_ref1 = Df/Df_ref, T_load1 = Df/DP_L
    den_cl1   = den_ol + [0 0 0 K_load * K_droop1];
    num_ref1  = [0 0 0 K_load];
    num_load1 = -K_load * [0 den_gt];

    % Fig 2 (Supplementary Integral Control):
    % Forward G = 0.06 / den_ol; Feedback H = K_droop2 + (K_sec*K_int)/s
    den_cl2   = [den_ol 0] + [0 0 0 K_load*K_droop2 K_load*K_sec*K_int];
    num_ref2  = [0 0 0 K_load 0];
    num_load2 = -K_load * conv([1 0], den_gt);
    num_load2 = [0 num_load2]; % align length 5

    sys_ref1  = tf(num_ref1,  den_cl1);
    sys_load1 = tf(num_load1, den_cl1);
    sys_ref2  = tf(num_ref2,  den_cl2);
    sys_load2 = tf(num_load2, den_cl2);

    t_eval = linspace(0, 15, 3001)';
    y_ref1_m  = step(sys_ref1,  t_eval);
    y_load1_m = step(sys_load1, t_eval);
    y_ref2_m  = step(sys_ref2,  t_eval);
    y_load2_m = step(sys_load2, t_eval);

    %% 2. Build Simulink Model for Fig 1 (No Supplementary Control)
    mdl1 = 'mdl_tut2_fig1_primary';
    if bdIsLoaded(mdl1), close_system(mdl1, 0); end
    new_system(mdl1); load_system(mdl1);
    set_param(mdl1, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10');

    assignin('base', 'ref_step_t2',  1.0);
    assignin('base', 'load_step_t2', 0.0);

    add_block('simulink/Sources/Step',            [mdl1 '/Ref Frequency'],  'Position', [25 90 60 120],    'Time', '0', 'Before', '0', 'After', 'ref_step_t2');
    add_block('simulink/Math Operations/Sum',     [mdl1 '/Sum1'],           'Position', [105 95 127 117],  'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Continuous/Transfer Fcn', [mdl1 '/Governor'],       'Position', [165 85 255 125],  'Numerator', '[1]',    'Denominator', '[0.08 1]', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn', [mdl1 '/Turbine'],        'Position', [295 85 385 125],  'Numerator', '[1]',    'Denominator', '[0.3 1]',  'NamePlacement', 'alternate');
    add_block('simulink/Sources/Step',            [mdl1 '/Change in Load'], 'Position', [425 5 460 35],    'Orientation', 'down', 'Time', '0', 'Before', '0', 'After', 'load_step_t2');
    add_block('simulink/Math Operations/Sum',     [mdl1 '/Sum2'],           'Position', [432 95 454 117],  'IconShape', 'round', 'Inputs', '-+|');
    add_block('simulink/Continuous/Transfer Fcn', [mdl1 '/Load'],           'Position', [495 85 585 125],  'Numerator', '[0.06]', 'Denominator', '[20 1]',   'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',    [mdl1 '/Droop 833.333'],  'Position', [305 180 385 215], 'Orientation', 'left', 'Gain', '833.333');
    add_block('simulink/Sinks/Scope',             [mdl1 '/Scope'],          'Position', [660 55 695 85]);
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/df_out'],         'Position', [650 110 710 138], 'VariableName', 'df', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/pm_out'],         'Position', [305 5 365 33],    'Orientation', 'left', 'VariableName', 'pm', 'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',           [mdl1 '/Clock'],          'Position', [500 185 530 215]);
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/t_out'],          'Position', [650 186 710 214], 'VariableName', 't',  'SaveFormat', 'Array');

    add_line(mdl1, 'Ref Frequency/1',  'Sum1/1',          'autorouting', 'on');
    add_line(mdl1, 'Sum1/1',           'Governor/1',      'autorouting', 'on');
    add_line(mdl1, 'Governor/1',       'Turbine/1',       'autorouting', 'on');
    add_line(mdl1, 'Turbine/1',        'pm_out/1',        'autorouting', 'on');
    add_line(mdl1, 'Change in Load/1', 'Sum2/1',          'autorouting', 'on');
    add_line(mdl1, 'Turbine/1',        'Sum2/2',          'autorouting', 'on');
    add_line(mdl1, 'Sum2/1',           'Load/1',          'autorouting', 'on');
    h = add_line(mdl1, 'Load/1',       'Scope/1',         'autorouting', 'on'); set_param(h, 'Name', 'df');
    add_line(mdl1, 'Load/1',           'df_out/1',        'autorouting', 'on');
    add_line(mdl1, 'Load/1',          'Droop 833.333/1', 'autorouting', 'smart');
    add_line(mdl1, 'Droop 833.333/1', 'Sum1/2',          'autorouting', 'smart');
    add_line(mdl1, 'Clock/1',          't_out/1',         'autorouting', 'on');

    save_system(mdl1, fullfile(paths.models, [mdl1 '.slx']));
    export_slx_diagram(mdl1, fullfile(paths.diagrams, 'diag_tut2_fig1.png'));

    % Sim Fig 1: Reference step
    assignin('base', 'ref_step_t2', 1.0); assignin('base', 'load_step_t2', 0.0);
    o1r = sim(mdl1, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t1r = get_sig(o1r, 't'); y1r = get_sig(o1r, 'df');

    % Sim Fig 1: Load step
    assignin('base', 'ref_step_t2', 0.0); assignin('base', 'load_step_t2', 1.0);
    o1l = sim(mdl1, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t1l = get_sig(o1l, 't'); y1l = get_sig(o1l, 'df'); pm1l = get_sig(o1l, 'pm');
    close_system(mdl1, 0);

    %% 3. Build Simulink Model for Fig 2 (With Supplementary Integral Control)
    mdl2 = 'mdl_tut2_fig2_supplementary';
    if bdIsLoaded(mdl2), close_system(mdl2, 0); end
    new_system(mdl2); load_system(mdl2);
    set_param(mdl2, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10');

    assignin('base', 'Ki_t2', 2.0);

    add_block('simulink/Sources/Step',            [mdl2 '/Ref Frequency'],  'Position', [170 5 205 35],    'Orientation', 'down', 'Time', '0', 'Before', '0', 'After', 'ref_step_t2');
    add_block('simulink/Math Operations/Sum',     [mdl2 '/Sum1'],           'Position', [176 95 200 119],  'IconShape', 'round', 'Inputs', '++-');
    add_block('simulink/Continuous/Transfer Fcn', [mdl2 '/Governor'],       'Position', [240 87 330 127],  'Numerator', '[1]',    'Denominator', '[0.08 1]', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn', [mdl2 '/Turbine'],        'Position', [365 87 455 127],  'Numerator', '[1]',    'Denominator', '[0.3 1]',  'NamePlacement', 'alternate');
    add_block('simulink/Sources/Step',            [mdl2 '/Change in Load'], 'Position', [495 5 530 35],    'Orientation', 'down', 'Time', '0', 'Before', '0', 'After', 'load_step_t2');
    add_block('simulink/Math Operations/Sum',     [mdl2 '/Sum2'],           'Position', [502 97 524 119],  'IconShape', 'round', 'Inputs', '-+|');
    add_block('simulink/Continuous/Transfer Fcn', [mdl2 '/Load'],           'Position', [560 87 650 127],  'Numerator', '[0.06]', 'Denominator', '[20 1]',   'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',    [mdl2 '/Droop 833.33'],   'Position', [150 165 226 200], 'Orientation', 'up',   'Gain', '833.33');
    add_block('simulink/Math Operations/Gain',    [mdl2 '/Bias 500'],       'Position', [55 235 120 265],  'Orientation', 'left', 'Gain', '500');
    add_block('simulink/Continuous/Transfer Fcn', [mdl2 '/Integral Gain'],  'Position', [35 87 125 127],   'Numerator', '[-Ki_t2]', 'Denominator', '[1 0]', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/Scope',             [mdl2 '/Scope'],          'Position', [720 55 755 85]);
    add_block('simulink/Sinks/To Workspace',      [mdl2 '/df_out'],         'Position', [710 110 770 138], 'VariableName', 'df', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl2 '/pm_out'],         'Position', [370 5 430 33],    'Orientation', 'left', 'VariableName', 'pm', 'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',           [mdl2 '/Clock'],          'Position', [565 280 595 310]);
    add_block('simulink/Sinks/To Workspace',      [mdl2 '/t_out'],          'Position', [710 281 770 309], 'VariableName', 't',  'SaveFormat', 'Array');

    add_line(mdl2, 'Ref Frequency/1',  'Sum1/1',          'autorouting', 'on');
    add_line(mdl2, 'Integral Gain/1',  'Sum1/2',          'autorouting', 'on');
    add_line(mdl2, 'Droop 833.33/1',   'Sum1/3',          'autorouting', 'on');
    add_line(mdl2, 'Sum1/1',           'Governor/1',      'autorouting', 'on');
    add_line(mdl2, 'Governor/1',       'Turbine/1',       'autorouting', 'on');
    add_line(mdl2, 'Turbine/1',        'pm_out/1',        'autorouting', 'on');
    add_line(mdl2, 'Change in Load/1', 'Sum2/1',          'autorouting', 'on');
    add_line(mdl2, 'Turbine/1',        'Sum2/2',          'autorouting', 'on');
    add_line(mdl2, 'Sum2/1',           'Load/1',          'autorouting', 'on');
    add_line(mdl2, 'Load/1',           'Scope/1',         'autorouting', 'on');
    add_line(mdl2, 'Load/1',           'df_out/1',        'autorouting', 'on');
    add_feedback_line(mdl2, 'Load/1', 'Bias 500/1', 250, 22, 0);
    add_feedback_line(mdl2, 'Load/1', 'Droop 833.33/1', 250, 22, 0);
    add_line(mdl2, 'Bias 500/1',      'Integral Gain/1', 'autorouting', 'smart');
    add_line(mdl2, 'Clock/1',          't_out/1',         'autorouting', 'on');

    save_system(mdl2, fullfile(paths.models, [mdl2 '.slx']));
    export_slx_diagram(mdl2, fullfile(paths.diagrams, 'diag_tut2_fig2.png'));

    % Sim Fig 2: Reference step
    assignin('base', 'ref_step_t2', 1.0); assignin('base', 'load_step_t2', 0.0);
    o2r = sim(mdl2, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t2r = get_sig(o2r, 't'); y2r = get_sig(o2r, 'df');

    % Sim Fig 2: Load step
    assignin('base', 'ref_step_t2', 0.0); assignin('base', 'load_step_t2', 1.0);
    o2l = sim(mdl2, 'StartTime', '0', 'StopTime', '15', 'MaxStep', '0.005');
    t2l = get_sig(o2l, 't'); y2l = get_sig(o2l, 'df'); pm2l = get_sig(o2l, 'pm');

    % Verification errors (MATLAB conv/step vs Simulink)
    err_1r = abs(interp_sig(t1r, y1r, t_eval) - y_ref1_m);
    err_1l = abs(interp_sig(t1l, y1l, t_eval) - y_load1_m);
    err_2r = abs(interp_sig(t2r, y2r, t_eval) - y_ref2_m);
    err_2l = abs(interp_sig(t2l, y2l, t_eval) - y_load2_m);

    %% 4. Plot Main-Body Figure: 2x2 Reference & Load Response + Verification
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, t_eval, y_ref1_m*1e3, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Fig. 1 Primary (MATLAB)');
    plot(ax1, t1r,    y1r*1e3,      '--', 'Color', C.amber,   'LineWidth', 1.3, 'DisplayName', 'Fig. 1 Primary (Simulink)');
    plot(ax1, t_eval, y_ref2_m*1e3, '-',  'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Fig. 2 Supplementary (MATLAB)');
    plot(ax1, t2r,    y2r*1e3,      ':',  'Color', C.teal,    'LineWidth', 1.5, 'DisplayName', 'Fig. 2 Supplementary (Simulink)');
    yline(ax1, 0, '-', 'Color', C.slate, 'LineWidth', 0.7, 'HandleVisibility', 'off');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Frequency Deviation \Deltaf (\times 10^{-3} Hz)');
    xlim(ax1, [0 12]);
    title(ax1, '(a) Unit Step in Reference Frequency (\DeltaP_L = 0)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    fill(ax2, [0 15 15 0], [-1.1765 -1.1765 0 0], C.fill_red, 'EdgeColor', 'none', 'FaceAlpha', 0.25, 'DisplayName', 'Steady-State Droop Eliminated');
    plot(ax2, t_eval, y_load1_m*1e3, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Fig. 1 Primary (MATLAB)');
    plot(ax2, t1l,    y1l*1e3,       '--', 'Color', C.amber,   'LineWidth', 1.3, 'DisplayName', 'Fig. 1 Primary (Simulink)');
    plot(ax2, t_eval, y_load2_m*1e3, '-',  'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Fig. 2 Supplementary (MATLAB)');
    plot(ax2, t2l,    y2l*1e3,       ':',  'Color', C.teal,    'LineWidth', 1.5, 'DisplayName', 'Fig. 2 Supplementary (Simulink)');
    yline(ax2, 0, '-', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Frequency Deviation \Deltaf (\times 10^{-3} Hz)');
    xlim(ax2, [0 15]);
    title(ax2, '(b) Unit Step Load Disturbance (\Deltaf_{ref} = 0)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.2);

    ax3 = nexttile; hold(ax3, 'on');
    semilogy(ax3, t_eval, max(err_1r, 1e-13), '-',  'Color', C.navy,    'LineWidth', 1.4, 'DisplayName', sprintf('Ref. Step (max = %.2e)', max(err_1r)));
    semilogy(ax3, t_eval, max(err_1l, 1e-13), '--', 'Color', C.crimson, 'LineWidth', 1.4, 'DisplayName', sprintf('Load Step (max = %.2e)', max(err_1l)));
    set(ax3, 'YScale', 'log');
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, '|MATLAB - Simulink| (Hz)');
    xlim(ax3, [0 15]); ylim(ax3, [1e-13 1e-4]);
    title(ax3, '(c) Fig. 1 Analytical vs. Simulink Residual', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    ax4 = nexttile; hold(ax4, 'on');
    semilogy(ax4, t_eval, max(err_2r, 1e-13), '-',  'Color', C.teal,    'LineWidth', 1.4, 'DisplayName', sprintf('Ref. Step (max = %.2e)', max(err_2r)));
    semilogy(ax4, t_eval, max(err_2l, 1e-13), '--', 'Color', C.purple,  'LineWidth', 1.4, 'DisplayName', sprintf('Load Step (max = %.2e)', max(err_2l)));
    set(ax4, 'YScale', 'log');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, '|MATLAB - Simulink| (Hz)');
    xlim(ax4, [0 15]); ylim(ax4, [1e-13 1e-4]);
    title(ax4, '(d) Fig. 2 Analytical vs. Simulink Residual', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(fig1, fullfile(paths.plots, 'fig_tut2_responses.png'));

    %% 4b. Extra Main-Body Figure: Turbine Mechanical Power & Load Sensitivity Bode
    w_t2 = logspace(-2, 1.5, 500);
    [ml1, ~] = bode(sys_load1, w_t2); ml1 = squeeze(ml1);
    [ml2, ~] = bode(sys_load2, w_t2); ml2 = squeeze(ml2);
    figP = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, t1l, pm1l, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', sprintf('Fig. 1 Primary (P_{m,\\infty} = %.4f p.u.)', pm1l(end)));
    plot(ax1, t2l, pm2l, '--', 'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', sprintf('Fig. 2 Supplementary (P_{m,\\infty} = %.4f p.u.)', pm2l(end)));
    yline(ax1, 1.0, ':', 'Color', C.slate, 'LineWidth', 1.0, 'DisplayName', 'Load Demand \DeltaP_L = 1.0 p.u.');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Turbine Power Output \DeltaP_m (p.u.)');
    xlim(ax1, [0 15]); ylim(ax1, [-0.05 1.38]);
    title(ax1, '(a) Turbine Mechanical Power Recovery Under Load Step', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    fill(ax2, [0.01 0.2 0.2 0.01], [-100 -100 -45 -45], C.fill_teal, 'EdgeColor', 'none', 'FaceAlpha', 0.30, 'DisplayName', 'Low-Freq. AGC Rejection Band');
    semilogx(ax2, w_t2, 20*log10(ml1), '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Fig. 1 |T_{L1}(j\omega)| (Finite DC Gain)');
    semilogx(ax2, w_t2, 20*log10(ml2), '--', 'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Fig. 2 |T_{L2}(j\omega)| (Zero DC Gain)');
    set(ax2, 'XScale', 'log');
    xlabel(ax2, 'Frequency \omega (rad/s)'); ylabel(ax2, 'Disturbance Sensitivity (dB)');
    xlim(ax2, [0.01 30]); ylim(ax2, [-100 -45]);
    title(ax2, '(b) Frequency-Domain Load Disturbance Rejection', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.5);
    save_pub_fig(figP, fullfile(paths.plots, 'fig_tut2_internal_power.png'));

    %% 5. Appendix B Extension: Integral Gain Ki Sweep & Pole Migration
    Ki_list = [0, 0.5, 1.0, 2.0, 4.0, 8.0];
    ki_cols = {C.slate, C.navy, C.teal, C.crimson, C.amber, C.purple};
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 3.3], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    assignin('base', 'ref_step_t2', 0.0); assignin('base', 'load_step_t2', 1.0);
    for k = 1:numel(Ki_list)
        Ki_cur = Ki_list(k);
        den_k = [den_ol 0] + [0 0 0 K_load*K_droop2 K_load*K_sec*Ki_cur];
        if Ki_cur == 0
            yk = y_load1_m;
            lbl = 'K_I = 0 (Primary Only)';
        else
            yk = step(tf(num_load2, den_k), t_eval);
            lbl = sprintf('K_I = %.1f', Ki_cur);
        end
        plot(ax1, t_eval, yk*1e3, 'Color', ki_cols{k}, 'LineWidth', 1.45, 'DisplayName', lbl);
    end
    yline(ax1, 0, ':', 'Color', C.black, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, '\Deltaf (\times 10^{-3} Hz)');
    xlim(ax1, [0 15]);
    title(ax1, '(a) Load Disturbance Recovery vs. Integral Gain K_I', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    Ki_fine = linspace(0, 14, 400);
    poles_mat = zeros(4, numel(Ki_fine));
    for k = 1:numel(Ki_fine)
        den_k = [den_ol 0] + [0 0 0 K_load*K_droop2 K_load*K_sec*Ki_fine(k)];
        poles_mat(:, k) = roots(den_k);
    end
    plot(ax2, real(poles_mat.'), imag(poles_mat.'), '.', 'Color', C.slate, 'MarkerSize', 3, 'HandleVisibility', 'off');
    p_fig1 = roots(den_cl1);
    p_fig2 = roots(den_cl2);
    plot(ax2, real(p_fig1), imag(p_fig1), 'o', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'MarkerSize', 6, 'DisplayName', 'Fig. 1 Poles (K_I = 0)');
    plot(ax2, real(p_fig2), imag(p_fig2), 's', 'Color', C.crimson, 'MarkerFaceColor', C.crimson, 'MarkerSize', 6, 'DisplayName', 'Fig. 2 Poles (K_I = 2)');
    xline(ax2, 0, '--', 'Color', C.crimson, 'LineWidth', 1.0, 'DisplayName', 'Stability Boundary');
    xlabel(ax2, 'Real Axis \sigma (s^{-1})'); ylabel(ax2, 'Imaginary Axis j\omega (rad/s)');
    xlim(ax2, [-15 1.5]); ylim(ax2, [-5 5]);
    title(ax2, '(b) Closed-Loop Pole Migration (K_I \in [0, 14])', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_tut2_ki_poles.png'));

    assignin('base', 'Ki_t2', 2.0);
    save_system(mdl2, fullfile(paths.models, [mdl2 '.slx']));
    close_system(mdl2, 0);

    %% Save Verified Metrics
    metrics.den_cl1             = den_cl1;
    metrics.den_cl2             = den_cl2;
    metrics.poles_fig1          = roots(den_cl1).';
    metrics.poles_fig2          = roots(den_cl2).';
    metrics.fig1_ref_ss_mHz     = y_ref1_m(end)*1e3;
    metrics.fig1_ref_peak_mHz   = max(y_ref1_m)*1e3;
    metrics.fig1_load_ss_mHz    = y_load1_m(end)*1e3;
    metrics.fig1_load_nadir_mHz = min(y_load1_m)*1e3;
    metrics.fig2_ref_ss_mHz     = y_ref2_m(end)*1e3;
    metrics.fig2_ref_peak_mHz   = max(y_ref2_m)*1e3;
    metrics.fig2_load_ss_mHz    = y_load2_m(end)*1e3;
    metrics.fig2_load_nadir_mHz = min(y_load2_m)*1e3;
    metrics.max_err_fig1_ref    = max(err_1r);
    metrics.max_err_fig1_load   = max(err_1l);
    metrics.max_err_fig2_ref    = max(err_2r);
    metrics.max_err_fig2_load   = max(err_2l);
    fprintf('  Done! Fig1 Load SS=%.4f mHz (nadir=%.4f mHz) | Fig2 Load SS=%.4e mHz (nadir=%.4f mHz) | max sim err=%.2e\n', ...
        metrics.fig1_load_ss_mHz, metrics.fig1_load_nadir_mHz, metrics.fig2_load_ss_mHz, metrics.fig2_load_nadir_mHz, max([err_1r;err_1l;err_2r;err_2l]));
end
