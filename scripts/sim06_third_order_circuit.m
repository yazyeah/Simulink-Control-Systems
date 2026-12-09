function metrics = sim06_third_order_circuit(paths, C)
% SIM06_THIRD_ORDER_CIRCUIT  Third-Order Electronic Circuit
% Buffered two-stage 3rd-order electronic circuit (RLC low-pass + buffer + active integrator)
% Covers:
%   1. Analytical derivation (documenting Eq.10 inverting minus sign vs Eq.11 magnitude convention)
%   2. MATLAB transfer function step responses: R1=1, R1=0, R1=100, L=1
%   3. Frequency domain: Bode, Nyquist, Pole-Zero map
%   4. Differential-equation Simulink model + linmod/ss2tf state-space verification
%   5. Extension (Appendix B): Continuous R1 damping sweep & pole migration + C2 bandwidth sensitivity

    fprintf('\n=== Running Third-Order Electronic Circuit: Buffered Third-Order Electronic Circuit ===\n');
    metrics = struct();

    % Nominal circuit parameters from Third-Order Electronic Circuit
    R1_nom = 1.0; L_nom = 0.5; C1_nom = 0.25;
    R2_nom = 10000; R3_nom = 10000; C2_nom = 0.0001;

    assignin('base', 'R1_t4', R1_nom);
    assignin('base', 'L_t4',  L_nom);
    assignin('base', 'C1_t4', C1_nom);
    assignin('base', 'R2_t4', R2_nom);
    assignin('base', 'R3_t4', R3_nom);
    assignin('base', 'C2_t4', C2_nom);

    %% 1. Build Differential-Equation Simulink Model (Fig. 11)
    mdl = 'mdl_tut4_circuit';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); load_system(mdl);
    set_param(mdl, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10');

    % Stage 1: d2v/dt2 = (1/(L*C1))*(Vi - v) - (R1/L)*(dv/dt)
    add_block('simulink/Sources/Step',           [mdl '/Step Vi'],    'Position', [20 80 55 110],    'Time', '0', 'Before', '0', 'After', '1');
    add_block('simulink/Math Operations/Sum',    [mdl '/Sum'],        'Position', [95 85 117 107],   'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',   [mdl '/Gain_LC'],    'Position', [145 73 255 117],  'Gain', '1/(L_t4*C1_t4)', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',    [mdl '/Sum2'],       'Position', [285 85 307 107],  'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Continuous/Integrator',  [mdl '/Integrator'], 'Position', [340 80 375 110],  'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',  [mdl '/Integrator2'],'Position', [420 80 455 110],  'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',   [mdl '/Gain_R1L'],   'Position', [315 148 410 186], 'Orientation', 'left', 'Gain', 'R1_t4/L_t4');

    % Stage 2 (Reference positive-polarity magnitude convention): dVo/dt = (1/(C2*R2))*v - (1/(C2*R3))*Vo
    add_block('simulink/Math Operations/Gain',   [mdl '/Gain2'],      'Position', [520 73 645 117],  'Gain', '1/(C2_t4*R2_t4)', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',    [mdl '/Sum1'],       'Position', [680 85 702 107],  'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Continuous/Integrator',  [mdl '/Integrator3'],'Position', [735 80 770 110],  'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',   [mdl '/Gain3'],      'Position', [685 152 810 190], 'Orientation', 'left', 'Gain', '1/(C2_t4*R3_t4)');
    add_block('simulink/Sinks/Scope',            [mdl '/Scope'],      'Position', [845 25 880 55]);
    add_block('simulink/Sinks/To Workspace',     [mdl '/Vo_out'],     'Position', [835 82 895 110],  'VariableName', 'Vo', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',     [mdl '/V_mid_out'],  'Position', [525 5 585 33],    'VariableName', 'Vm', 'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',          [mdl '/Clock'],      'Position', [610 245 640 275]);
    add_block('simulink/Sinks/To Workspace',     [mdl '/t_out'],      'Position', [835 246 895 274], 'VariableName', 't',  'SaveFormat', 'Array');

    add_line(mdl, 'Step Vi/1',     'Sum/1',         'autorouting', 'smart');
    add_line(mdl, 'Sum/1',         'Gain_LC/1',     'autorouting', 'smart');
    add_line(mdl, 'Gain_LC/1',     'Sum2/1',        'autorouting', 'smart');
    add_line(mdl, 'Sum2/1',        'Integrator/1',  'autorouting', 'smart');
    add_line(mdl, 'Integrator/1',  'Integrator2/1', 'autorouting', 'smart');
    add_line(mdl, 'Integrator/1',  'Gain_R1L/1',    'autorouting', 'smart');
    add_line(mdl, 'Gain_R1L/1',    'Sum2/2',        'autorouting', 'smart');
    hV = add_line(mdl, 'Integrator2/1', 'Gain2/1',  'autorouting', 'smart'); set_param(hV, 'Name', 'v');
    add_line(mdl, 'Integrator2/1', 'V_mid_out/1',   'autorouting', 'smart');
    % Clean non-crossing outer Stage-1 feedback along y = 215
    add_feedback_line(mdl, 'Integrator2/1', 'Sum/2', 215, 22, 0);
    add_line(mdl, 'Gain2/1',       'Sum1/1',        'autorouting', 'smart');
    add_line(mdl, 'Sum1/1',        'Integrator3/1', 'autorouting', 'smart');
    hVo = add_line(mdl, 'Integrator3/1', 'Vo_out/1','autorouting', 'smart'); set_param(hVo, 'Name', 'Vo');
    add_line(mdl, 'Integrator3/1', 'Scope/1',       'autorouting', 'smart');
    add_line(mdl, 'Integrator3/1', 'Gain3/1',       'autorouting', 'smart');
    add_line(mdl, 'Gain3/1',       'Sum1/2',        'autorouting', 'smart');
    add_line(mdl, 'Clock/1',       't_out/1',       'autorouting', 'smart');

    save_system(mdl, fullfile(paths.models, [mdl '.slx']));
    export_slx_diagram(mdl, fullfile(paths.diagrams, 'diag_tut4_circuit.png'));

    %% 2. Build linmod Extraction Version (In1 / Out1)
    mdl_lin = 'mdl_tut4_linmod';
    if bdIsLoaded(mdl_lin), close_system(mdl_lin, 0); end
    save_system(mdl, fullfile(paths.models, [mdl_lin '.slx']));
    load_system(mdl_lin);
    delete_line(mdl_lin, 'Step Vi/1', 'Sum/1');
    delete_block([mdl_lin '/Step Vi']);
    add_block('simulink/Sources/In1',  [mdl_lin '/Vi_in'],  'Position', [20 88 50 102]);
    add_block('simulink/Sinks/Out1',   [mdl_lin '/Vo_port'],'Position', [845 140 875 154]);
    add_line(mdl_lin, 'Vi_in/1',       'Sum/1',     'autorouting', 'on');
    add_line(mdl_lin, 'Integrator3/1', 'Vo_port/1', 'autorouting', 'on');
    save_system(mdl_lin, fullfile(paths.models, [mdl_lin '.slx']));
    export_slx_diagram(mdl_lin, fullfile(paths.diagrams, 'diag_tut4_linmod.png'));

    [A_t4, B_t4, C_t4, D_t4] = linmod(mdl_lin);
    [num_lin, den_lin] = ss2tf(A_t4, B_t4, C_t4, D_t4);
    close_system(mdl_lin, 0);
    load_system(fullfile(paths.models, [mdl '.slx']));

    %% 3. Simulate All 4 Required Parameter Regimes (Simulink + MATLAB TF)
    make_tf = @(R1, L, C1, R2, R3, C2) tf([0 0 0 R3], ...
        [L*R2*R3*C1*C2, R1*R2*R3*C1*C2 + R2*L*C1, R2*R3*C2 + R2*R1*C1, R2]);

    % Case 1: Nominal (R1=1, L=0.5)
    assignin('base', 'R1_t4', 1.0); assignin('base', 'L_t4', 0.5);
    o_nom = sim(mdl, 'StartTime', '0', 'StopTime', '6', 'MaxStep', '0.005');
    t_nom = get_sig(o_nom, 't'); y_nom = get_sig(o_nom, 'Vo'); vm_nom = get_sig(o_nom, 'Vm');
    sys_nom = make_tf(1.0, 0.5, C1_nom, R2_nom, R3_nom, C2_nom);
    t_nom_m = linspace(0, 6, 3001)';
    y_nom_m = step(sys_nom, t_nom_m);
    err_nom = max(abs(interp_sig(t_nom, y_nom, t_nom_m) - y_nom_m));

    % Case 2: Undamped (R1=0, L=0.5)
    assignin('base', 'R1_t4', 0.0); assignin('base', 'L_t4', 0.5);
    o_r0 = sim(mdl, 'StartTime', '0', 'StopTime', '12', 'MaxStep', '0.005');
    t_r0 = get_sig(o_r0, 't'); y_r0 = get_sig(o_r0, 'Vo');
    sys_r0 = make_tf(0.0, 0.5, C1_nom, R2_nom, R3_nom, C2_nom);
    t_r0_m = linspace(0, 12, 3001)';
    y_r0_m = step(sys_r0, t_r0_m);

    % Case 3: Overdamped High Resistance (R1=100, L=0.5)
    assignin('base', 'R1_t4', 100.0); assignin('base', 'L_t4', 0.5);
    o_r100 = sim(mdl, 'StartTime', '0', 'StopTime', '150', 'MaxStep', '0.1');
    t_r100 = get_sig(o_r100, 't'); y_r100 = get_sig(o_r100, 'Vo');
    sys_r100 = make_tf(100.0, 0.5, C1_nom, R2_nom, R3_nom, C2_nom);
    t_r100_m = linspace(0, 150, 3001)';
    y_r100_m = step(sys_r100, t_r100_m);

    % Case 4: Increased Inductance (R1=1, L=1.0)
    assignin('base', 'R1_t4', 1.0); assignin('base', 'L_t4', 1.0);
    o_L1 = sim(mdl, 'StartTime', '0', 'StopTime', '8', 'MaxStep', '0.005');
    t_L1 = get_sig(o_L1, 't'); y_L1 = get_sig(o_L1, 'Vo');
    sys_L1 = make_tf(1.0, 1.0, C1_nom, R2_nom, R3_nom, C2_nom);
    t_L1_m = linspace(0, 8, 3001)';
    y_L1_m = step(sys_L1, t_L1_m);

    % Restore nominal & close
    assignin('base', 'R1_t4', 1.0); assignin('base', 'L_t4', 0.5);
    save_system(mdl, fullfile(paths.models, [mdl '.slx']));
    close_system(mdl, 0);

    %% 4. Main-Body Plot 1: 2x2 Step Responses Across All 4 Regimes
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [0 6 6 0], [0.98 0.98 1.02 1.02], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.4, 'DisplayName', '\pm2% Band');
    plot(ax1, t_nom_m, y_nom_m,  '-',  'Color', C.navy,    'LineWidth', 1.8, 'DisplayName', 'MATLAB TF (Eq. 11)');
    plot(ax1, t_nom,   y_nom,    '--', 'Color', C.amber,   'LineWidth', 1.4, 'DisplayName', 'Simulink ODE Model');
    plot(ax1, t_nom,   vm_nom,   ':',  'Color', C.teal,    'LineWidth', 1.3, 'DisplayName', 'Stage-1 Buffer Output v(t)');
    plot(ax1, t_nom,   -y_nom,   '-.', 'Color', C.crimson, 'LineWidth', 1.2, 'DisplayName', 'Physical Inverting -V_o(t) (Eq. 10)');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Voltage (V)');
    xlim(ax1, [0 6]); ylim(ax1, [-1.15 1.35]);
    title(ax1, '(a) Nominal (R_1 = 1 \Omega, L = 0.5 H) & Polarity', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'east', 'Box', 'on', 'FontSize', 7.0);

    ax2 = nexttile; hold(ax2, 'on');
    plot(ax2, t_r0_m, y_r0_m, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'MATLAB TF');
    plot(ax2, t_r0,   y_r0,   '--', 'Color', C.crimson, 'LineWidth', 1.4, 'DisplayName', 'Simulink Model');
    yline(ax2, 1.0, ':', 'Color', C.slate, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Output Voltage V_o (V)');
    xlim(ax2, [0 12]); ylim(ax2, [-0.05 1.42]);
    title(ax2, '(b) Undamped RLC (R_1 = 0 \Omega, Sustained Oscillation)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    ax3 = nexttile; hold(ax3, 'on');
    plot(ax3, t_r100_m, y_r100_m, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'MATLAB TF');
    plot(ax3, t_r100,   y_r100,   '--', 'Color', C.crimson, 'LineWidth', 1.4, 'DisplayName', 'Simulink Model');
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, 'Output Voltage V_o (V)');
    xlim(ax3, [0 150]); ylim(ax3, [-0.02 1.08]);
    title(ax3, '(c) Overdamped High Resistance (R_1 = 100 \Omega)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    ax4 = nexttile; hold(ax4, 'on');
    fill(ax4, [0 8 8 0], [0.98 0.98 1.02 1.02], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.4, 'HandleVisibility', 'off');
    plot(ax4, t_nom,  y_nom,  ':',  'Color', C.slate,   'LineWidth', 1.3, 'DisplayName', 'Baseline (L = 0.5 H)');
    plot(ax4, t_L1_m, y_L1_m, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'MATLAB TF (L = 1.0 H)');
    plot(ax4, t_L1,   y_L1,   '--', 'Color', C.crimson, 'LineWidth', 1.4, 'DisplayName', 'Simulink (L = 1.0 H)');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, 'Output Voltage V_o (V)');
    xlim(ax4, [0 8]); ylim(ax4, [-0.05 1.18]);
    title(ax4, '(d) Increased Inductance (R_1 = 1 \Omega, L = 1.0 H)', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.8);

    save_pub_fig(fig1, fullfile(paths.plots, 'fig_tut4_step_cases.png'));

    %% 5. Main-Body Plot 2: Frequency-Domain Analysis (Bode, Nyquist, Pole-Zero)
    w_vec = logspace(-1, 1.3, 600);
    [mag1, ph1] = bode(sys_nom, w_vec); mag1 = squeeze(mag1); ph1 = squeeze(ph1);
    [mag2, ph2] = bode(sys_L1,  w_vec); mag2 = squeeze(mag2); ph2 = squeeze(ph2);
    [re1, im1]  = nyquist(sys_nom, logspace(-2, 2.5, 1000)); re1 = squeeze(re1); im1 = squeeze(im1);
    p_nom = pole(sys_nom); p_L1 = pole(sys_L1); p_r0 = pole(sys_r0);

    fig2 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    semilogx(ax1, w_vec, 20*log10(mag1), '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', 'Nominal (R_1=1 \Omega, L=0.5 H)');
    semilogx(ax1, w_vec, 20*log10(mag2), '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'L = 1.0 H');
    yline(ax1, -3, ':', 'Color', C.slate, 'LineWidth', 1.0, 'DisplayName', '-3 dB Cutoff');
    set(ax1, 'XScale', 'log');
    xlabel(ax1, 'Frequency \omega (rad/s)'); ylabel(ax1, 'Magnitude (dB)');
    xlim(ax1, [0.1 20]); ylim(ax1, [-65 10]);
    title(ax1, '(a) Bode Magnitude Response', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    semilogx(ax2, w_vec, ph1, '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', 'Nominal (L = 0.5 H)');
    semilogx(ax2, w_vec, ph2, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'L = 1.0 H');
    yline(ax2, -180, ':', 'Color', C.slate, 'LineWidth', 1.0, 'DisplayName', '-180^\circ Phase');
    set(ax2, 'XScale', 'log');
    xlabel(ax2, 'Frequency \omega (rad/s)'); ylabel(ax2, 'Phase (deg)');
    xlim(ax2, [0.1 20]); ylim(ax2, [-275 10]);
    title(ax2, '(b) Bode Phase Response (-270^\circ Asymptote)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.8);

    ax3 = nexttile; hold(ax3, 'on');
    plot(ax3, re1,  im1, '-',  'Color', C.navy,  'LineWidth', 1.6, 'DisplayName', '\omega > 0');
    plot(ax3, re1, -im1, '--', 'Color', C.slate, 'LineWidth', 1.1, 'DisplayName', '\omega < 0 (Mirror)');
    plot(ax3, -1, 0, '+', 'Color', C.crimson, 'MarkerSize', 8, 'LineWidth', 1.6, 'DisplayName', 'Critical Point (-1, 0)');
    xlabel(ax3, 'Real Axis'); ylabel(ax3, 'Imaginary Axis');
    xlim(ax3, [-1.15 1.15]); ylim(ax3, [-0.85 0.85]);
    title(ax3, '(c) Nyquist Diagram (Nominal R_1 = 1 \Omega)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.8);

    ax4 = nexttile; hold(ax4, 'on');
    plot(ax4, real(p_nom), imag(p_nom), 'x', 'Color', C.navy,    'MarkerSize', 9, 'LineWidth', 2.0, 'DisplayName', 'Nominal (R_1=1, L=0.5)');
    plot(ax4, real(p_L1),  imag(p_L1),  'o', 'Color', C.teal,    'MarkerSize', 7, 'LineWidth', 1.6, 'DisplayName', 'L = 1.0 H');
    plot(ax4, real(p_r0),  imag(p_r0),  's', 'Color', C.crimson, 'MarkerSize', 7, 'LineWidth', 1.6, 'DisplayName', 'Undamped (R_1=0)');
    xline(ax4, 0, '--', 'Color', C.crimson, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    yline(ax4, 0, ':',  'Color', C.slate,   'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax4, 'Real Axis \sigma (s^{-1})'); ylabel(ax4, 'Imaginary Axis j\omega (rad/s)');
    xlim(ax4, [-1.5 0.3]); ylim(ax4, [-3.5 3.5]);
    title(ax4, '(d) Pole-Zero Map Comparison', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.8);

    save_pub_fig(fig2, fullfile(paths.plots, 'fig_tut4_freq_domain.png'));

    %% 5b. Extra Main-Body Figure: Stage-by-Stage Decoupled Signal & Bode Decomposition
    G_stage1 = tf(1, [L_nom*C1_nom, R1_nom*C1_nom, 1]);
    G_stage2 = tf(R3_nom/R2_nom, [R3_nom*C2_nom, 1]);
    [ms1, ~] = bode(G_stage1, w_vec); ms1 = squeeze(ms1);
    [ms2, ~] = bode(G_stage2, w_vec); ms2 = squeeze(ms2);

    fig3 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [t_nom; flipud(t_nom)], [y_nom; flipud(vm_nom)], C.fill_teal, 'EdgeColor', 'none', 'FaceAlpha', 0.25, 'DisplayName', 'Stage-2 Smoothing Attenuation');
    plot(ax1, t_nom, vm_nom, '-',  'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Stage-1 RLC Buffer Output v(t)');
    plot(ax1, t_nom, y_nom,  '--', 'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Stage-2 Final Output V_o(t)');
    yline(ax1, 1.0, ':', 'Color', C.slate, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Voltage (V)');
    xlim(ax1, [0 6]); ylim(ax1, [-0.05 1.38]);
    title(ax1, '(a) Stage-1 RLC Overshoot vs. Stage-2 Smoothing', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    semilogx(ax2, w_vec, 20*log10(ms1), '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'Stage 1: 2nd-Order RLC (-40 dB/dec)');
    semilogx(ax2, w_vec, 20*log10(ms2), '-.', 'Color', C.teal,    'LineWidth', 1.5, 'DisplayName', 'Stage 2: 1st-Order Lag (-20 dB/dec)');
    semilogx(ax2, w_vec, 20*log10(mag1),'-',  'Color', C.navy,    'LineWidth', 1.8, 'DisplayName', 'Combined 3rd-Order (-60 dB/dec)');
    set(ax2, 'XScale', 'log');
    xlabel(ax2, 'Frequency \omega (rad/s)'); ylabel(ax2, 'Magnitude (dB)');
    xlim(ax2, [0.1 20]); ylim(ax2, [-65 10]);
    title(ax2, '(b) Buffered Cascade Bode Magnitude Synthesis', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.3);
    save_pub_fig(fig3, fullfile(paths.plots, 'fig_tut4_stage_breakdown.png'));

    %% 6. Appendix B Extension: Continuous R1 Damping Sweep & Pole Locus
    R1_sweep = [0, 0.5, 1.0, 2.0, 4.0, 10.0];
    cols6 = {C.crimson, C.amber, C.navy, C.teal, C.green, C.purple};
    t_sw = linspace(0, 10, 1000);
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    for k = 1:numel(R1_sweep)
        sk = make_tf(R1_sweep(k), L_nom, C1_nom, R2_nom, R3_nom, C2_nom);
        yk = step(sk, t_sw);
        plot(ax1, t_sw, yk, 'Color', cols6{k}, 'LineWidth', 1.45, 'DisplayName', sprintf('R_1 = %.1f \\Omega', R1_sweep(k)));
    end
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Output Voltage V_o (V)');
    xlim(ax1, [0 10]); ylim(ax1, [-0.05 1.38]);
    title(ax1, '(a) Step Response Across Resistance R_1 Sweep', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    R1_fine = linspace(0, 6, 400);
    pm = zeros(3, numel(R1_fine));
    for k = 1:numel(R1_fine)
        pm(:, k) = pole(make_tf(R1_fine(k), L_nom, C1_nom, R2_nom, R3_nom, C2_nom));
    end
    plot(ax2, real(pm.'), imag(pm.'), '.', 'Color', C.navy, 'MarkerSize', 3.5, 'DisplayName', 'Pole Locus (R_1: 0 \rightarrow 6 \Omega)');
    % Critical damping for Stage 1 RLC: R1_crit = 2*sqrt(L/C1) = 2*sqrt(2) = 2.8284 ohm
    p_crit = pole(make_tf(2*sqrt(L_nom/C1_nom), L_nom, C1_nom, R2_nom, R3_nom, C2_nom));
    plot(ax2, real(p_crit), imag(p_crit), 'd', 'Color', C.crimson, 'MarkerFaceColor', C.crimson, 'MarkerSize', 7, 'DisplayName', 'Stage-1 Critical (R_1 = 2.83 \Omega)');
    xline(ax2, 0, '--', 'Color', C.crimson, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xlabel(ax2, 'Real Axis \sigma (s^{-1})'); ylabel(ax2, 'Imaginary Axis j\omega (rad/s)');
    xlim(ax2, [-12 0.5]); ylim(ax2, [-3.5 3.5]);
    title(ax2, '(b) Circuit Pole Migration Under R_1 Variation', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.8);
    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_tut4_param_sweep.png'));

    %% Save Verified Metrics
    i_nom  = stepinfo(y_nom,  t_nom,  1.0);
    i_r100 = stepinfo(y_r100, t_r100, 1.0);
    i_L1   = stepinfo(y_L1,   t_L1,   1.0);
    bw_nom = bandwidth(sys_nom);
    [gm_nom, pm_nom] = margin(sys_nom);
    metrics.linmod_num        = num_lin;
    metrics.linmod_den        = den_lin;
    metrics.sim_vs_tf_max_err = err_nom;
    metrics.poles_nominal     = p_nom.';
    metrics.poles_L1          = p_L1.';
    metrics.nom_rise_s        = i_nom.RiseTime;
    metrics.nom_settling_s    = i_nom.SettlingTime;
    metrics.nom_overshoot_pct = i_nom.Overshoot;
    metrics.r0_peak           = max(y_r0);
    metrics.r0_trough_ss      = min(y_r0(t_r0 > 4));
    metrics.r100_settling_s   = i_r100.SettlingTime;
    metrics.L1_overshoot_pct  = i_L1.Overshoot;
    metrics.L1_settling_s     = i_L1.SettlingTime;
    metrics.nom_bandwidth_rad = bw_nom;
    metrics.nom_gm_db         = 20*log10(gm_nom);
    metrics.nom_pm_deg        = pm_nom;
    fprintf('  Done! linmod den=[%s], err=%.2e | Nom Ts=%.3fs OS=%.2f%% | L=1 OS=%.2f%% | R1=100 Ts=%.2fs | BW=%.3f rad/s\n', ...
        num2str(round(den_lin,3)), err_nom, i_nom.SettlingTime, i_nom.Overshoot, i_L1.Overshoot, i_r100.SettlingTime, bw_nom);
end
