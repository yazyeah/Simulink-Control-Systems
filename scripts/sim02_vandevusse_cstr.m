function metrics = sim02_vandevusse_cstr(paths, C)
% SIM02_VANDEVUSSE_CSTR  Van de Vusse CSTR (Baseline)
% Part 1: Open-loop Van de Vusse CSTR — Transfer Function vs State-Space equivalence
% Part 2: Closed-loop Default Parallel PID vs Real Analog Interacting PID (masked & unmasked)
% Extension (Appendix B): Filter factor alpha & tau_D sensitivity + Actuator saturation & transport delay

    fprintf('\n=== Running Van de Vusse CSTR: Van de Vusse CSTR Reactor ===\n');
    metrics = struct();

    % State-space matrices from Van de Vusse CSTR
    A_vv = [-2.4048, 0; 0.83333, -2.2381];
    B_vv = [7, 0.5714; -1.117, 0];
    C_vv = [0, 1];
    D_vv = [0, 0];
    assignin('base', 'A_vv', A_vv);
    assignin('base', 'B_vv', B_vv);
    assignin('base', 'C_vv', C_vv);
    assignin('base', 'D_vv', D_vv);

    %% 1. Open-Loop Equivalence Model (TF vs State-Space)
    mdl_ol = 'mdl_ex1_openloop';
    if bdIsLoaded(mdl_ol), close_system(mdl_ol, 0); end
    new_system(mdl_ol); load_system(mdl_ol);
    set_param(mdl_ol, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');

    add_block('simulink/Sources/Step',            [mdl_ol '/Step Input'],     'Position', [30 55 65 85],    'Time', '1', 'Before', '0', 'After', '1');
    add_block('simulink/Sources/Constant',        [mdl_ol '/Disturbance 0'],  'Position', [30 165 65 195],  'Value', '0');
    add_block('simulink/Continuous/Transfer Fcn', [mdl_ol '/Transfer Fcn'],   'Position', [175 45 320 95],  'Numerator', '[-1.117 3.1472]', 'Denominator', '[1 4.6429 5.3821]');
    add_block('simulink/Signal Routing/Mux',      [mdl_ol '/Input Mux'],      'Position', [125 145 130 190], 'Inputs', '2');
    add_block('simulink/Continuous/State-Space',  [mdl_ol '/State-Space'],    'Position', [185 142 310 192], 'A', 'A_vv', 'B', 'B_vv', 'C', 'C_vv', 'D', 'D_vv');
    add_block('simulink/Signal Routing/Mux',      [mdl_ol '/Compare Mux'],    'Position', [395 95 400 140],  'Inputs', '2');
    add_block('simulink/Sinks/Scope',             [mdl_ol '/Scope'],          'Position', [450 100 485 135]);
    add_block('simulink/Sinks/To Workspace',      [mdl_ol '/u_out'],          'Position', [440 10 500 36],   'VariableName', 'u_ol',  'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl_ol '/y_tf_out'],       'Position', [440 50 500 76],   'VariableName', 'y_tf',  'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl_ol '/y_ss_out'],       'Position', [440 160 500 186], 'VariableName', 'y_ss',  'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',           [mdl_ol '/Clock'],          'Position', [225 225 255 255]);
    add_block('simulink/Sinks/To Workspace',      [mdl_ol '/t_out'],          'Position', [440 226 500 254], 'VariableName', 't_ol',  'SaveFormat', 'Array');

    add_line(mdl_ol, 'Step Input/1',    'Transfer Fcn/1', 'autorouting', 'on');
    add_line(mdl_ol, 'Step Input/1',    'Input Mux/1',    'autorouting', 'on');
    add_line(mdl_ol, 'Step Input/1',    'u_out/1',        'autorouting', 'on');
    add_line(mdl_ol, 'Disturbance 0/1', 'Input Mux/2',    'autorouting', 'on');
    add_line(mdl_ol, 'Input Mux/1',     'State-Space/1',  'autorouting', 'on');
    add_line(mdl_ol, 'Transfer Fcn/1',  'Compare Mux/1',  'autorouting', 'on');
    add_line(mdl_ol, 'Transfer Fcn/1',  'y_tf_out/1',     'autorouting', 'on');
    add_line(mdl_ol, 'State-Space/1',   'Compare Mux/2',  'autorouting', 'on');
    add_line(mdl_ol, 'State-Space/1',   'y_ss_out/1',     'autorouting', 'on');
    add_line(mdl_ol, 'Compare Mux/1',   'Scope/1',        'autorouting', 'on');
    add_line(mdl_ol, 'Clock/1',         't_out/1',        'autorouting', 'on');

    save_system(mdl_ol, fullfile(paths.models, [mdl_ol '.slx']));
    export_slx_diagram(mdl_ol, fullfile(paths.diagrams, 'diag_ex1_openloop.png'));

    out_ol = sim(mdl_ol, 'StartTime', '0', 'StopTime', '6', 'MaxStep', '0.005');
    t_ol = get_sig(out_ol, 't_ol');
    u_ol = get_sig(out_ol, 'u_ol');
    y_tf = get_sig(out_ol, 'y_tf');
    y_ss = get_sig(out_ol, 'y_ss');
    close_system(mdl_ol, 0);

    % Derived TF from State Space for comparison
    [num_ss, den_ss] = ss2tf(A_vv, B_vv, C_vv, D_vv, 1);
    ol_diff = abs(y_tf - y_ss);
    [y_min_ol, idx_min_ol] = min(y_tf);
    t_min_ol = t_ol(idx_min_ol);
    y_ss_final = y_tf(end);

    % Plot Figure 1: Open-Loop TF vs State-Space & Inverse Response
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 3.3], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    idx_inv = (t_ol >= 1.0) & (y_tf <= 0);
    if any(idx_inv)
        t_inv = t_ol(idx_inv); y_inv = y_tf(idx_inv);
        fill(ax1, [t_inv; flipud(t_inv)], [y_inv; zeros(size(y_inv))], C.fill_red, 'EdgeColor', 'none', 'FaceAlpha', 0.55, 'DisplayName', 'Inverse-Response Region');
    end
    plot(ax1, t_ol, y_tf, '-',  'Color', C.navy,    'LineWidth', 1.9, 'DisplayName', 'Transfer Function Model');
    plot(ax1, t_ol, y_ss, '--', 'Color', C.crimson, 'LineWidth', 1.4, 'DisplayName', 'State-Space Model (u_1)');
    yline(ax1, 0, '-', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    yline(ax1, y_ss_final, ':', 'Color', C.slate, 'LineWidth', 1.0, 'DisplayName', sprintf('Steady State (%.4f)', y_ss_final));
    plot(ax1, t_min_ol, y_min_ol, 'o', 'Color', C.crimson, 'MarkerFaceColor', C.crimson, 'MarkerSize', 5, 'HandleVisibility', 'off');
    text(ax1, 0.15, -0.17, sprintf('Inverse Min = %.4f at t = %.2f min', y_min_ol, t_min_ol), 'FontSize', 8.2, 'Color', C.crimson);
    xlabel(ax1, 'Time t (min)'); ylabel(ax1, 'Measured Output y (mol/L)');
    xlim(ax1, [0 6]); ylim(ax1, [-0.23 0.72]);
    title(ax1, '(a) Open-Loop Step Response (TF vs. State Space)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'east', 'Box', 'on', 'FontSize', 7.8);

    ax2 = nexttile; hold(ax2, 'on');
    yyaxis(ax2, 'left');
    area(ax2, t_ol, ol_diff*1e5, 'FaceColor', C.fill_blue, 'EdgeColor', C.navy, 'FaceAlpha', 0.45, 'LineWidth', 1.2, 'DisplayName', '|y_{TF}(t) - y_{SS}(t)|');
    ylabel(ax2, 'Absolute Difference (\times 10^{-5} mol/L)');
    ax2.YColor = C.navy;
    yyaxis(ax2, 'right');
    plot(ax2, t_ol, u_ol, '--', 'Color', C.teal, 'LineWidth', 1.3, 'DisplayName', 'Step Input u(t)');
    ylabel(ax2, 'Manipulated Input u (min^{-1})');
    ax2.YColor = C.teal;
    ylim(ax2, [-0.1 1.25]);
    xlabel(ax2, 'Time t (min)'); xlim(ax2, [0 6]);
    title(ax2, '(b) Pointwise Model Discrepancy & Input Profile', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(fig1, fullfile(paths.plots, 'fig_ex1_openloop.png'));

    %% 2. Closed-Loop Default Parallel PID Model (Figure M2.8)
    mdl_def = 'mdl_ex1_closedloop_default_pid';
    if bdIsLoaded(mdl_def), close_system(mdl_def, 0); end
    new_system(mdl_def); load_system(mdl_def);
    set_param(mdl_def, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');

    assignin('base', 'P_vv', 1.89);
    assignin('base', 'I_vv', 1.89 / 1.23);
    assignin('base', 'D_vv_pid', 0.0);
    assignin('base', 'N_vv', 100.0);

    add_block('simulink/Sources/Step',                [mdl_def '/step setpoint'], 'Position', [30 100 65 130],   'Time', '1', 'Before', '0', 'After', '1');
    add_block('simulink/Math Operations/Sum',         [mdl_def '/Sum'],           'Position', [120 103 145 133], 'IconShape', 'rectangular', 'Inputs', '+-');
    add_block('simulink/Continuous/PID Controller',   [mdl_def '/PID Controller'],'Position', [195 97 255 137],  'Form', 'Parallel', 'P', 'P_vv', 'I', 'I_vv', 'D', 'D_vv_pid', 'N', 'N_vv', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn',     [mdl_def '/Process'],       'Position', [315 92 465 142],  'Numerator', '[-1.117 3.1472]', 'Denominator', '[1 4.6429 5.3821]', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/To Workspace',          [mdl_def '/setpoint'],      'Position', [170 15 230 43],   'VariableName', 'r', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',          [mdl_def '/manipulated'],   'Position', [525 15 585 43],   'VariableName', 'u', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',          [mdl_def '/output'],        'Position', [525 103 585 131], 'VariableName', 'y', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',               [mdl_def '/Clock'],         'Position', [320 205 350 235]);
    add_block('simulink/Sinks/To Workspace',          [mdl_def '/time'],          'Position', [525 206 585 234], 'VariableName', 't', 'SaveFormat', 'Array');

    add_line(mdl_def, 'step setpoint/1',  'Sum/1',            'autorouting', 'on');
    add_line(mdl_def, 'step setpoint/1',  'setpoint/1',       'autorouting', 'on');
    add_line(mdl_def, 'Sum/1',            'PID Controller/1', 'autorouting', 'on');
    add_line(mdl_def, 'PID Controller/1', 'Process/1',        'autorouting', 'on');
    add_line(mdl_def, 'PID Controller/1', 'manipulated/1',    'autorouting', 'on');
    add_line(mdl_def, 'Process/1',        'output/1',         'autorouting', 'on');
    add_feedback_line(mdl_def, 'Process/1', 'Sum/2', 176, 22, -22);
    add_line(mdl_def, 'Clock/1',          'time/1',           'autorouting', 'on');

    save_system(mdl_def, fullfile(paths.models, [mdl_def '.slx']));
    export_slx_diagram(mdl_def, fullfile(paths.diagrams, 'diag_ex1_default_pid.png'));

    %% 3. Closed-Loop Real Analog PID Model (Masked & Unmasked exact Van de Vusse CSTR Q2)
    mdl_real = 'mdl_ex1_closedloop_real_pid';
    if bdIsLoaded(mdl_real), close_system(mdl_real, 0); end
    new_system(mdl_real); load_system(mdl_real);
    set_param(mdl_real, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');

    add_block('simulink/Sources/Step',               [mdl_real '/step setpoint'], 'Position', [30 95 65 125],   'Time', '1', 'Before', '0', 'After', '1');
    add_block('simulink/Ports & Subsystems/Subsystem',[mdl_real '/Real PID'],     'Position', [155 82 258 158], 'NamePlacement', 'alternate');
    % Clear default subsystem contents and build exact Van de Vusse CSTR unmasked Real PID
    sub = [mdl_real '/Real PID'];
    delete_line(sub, 'In1/1', 'Out1/1');
    delete_block([sub '/In1']); delete_block([sub '/Out1']);

    add_block('simulink/Sources/In1',             [sub '/r'],          'Position', [30 50 60 64]);
    add_block('simulink/Sources/In1',             [sub '/y'],          'Position', [30 110 60 124]);
    add_block('simulink/Math Operations/Sum',     [sub '/Sum'],        'Position', [110 62 135 112], 'IconShape', 'rectangular', 'Inputs', '+-');
    add_block('simulink/Math Operations/Gain',    [sub '/kc'],         'Position', [185 69 235 105], 'Gain', 'kc');
    add_block('simulink/Continuous/Transfer Fcn', [sub '/Integral'],   'Position', [285 62 395 112], 'Numerator', '[taui 1]', 'Denominator', '[taui 0]');
    add_block('simulink/Continuous/Transfer Fcn', [sub '/Derivative'], 'Position', [445 62 585 112], 'Numerator', 'numD',     'Denominator', 'denD');
    add_block('simulink/Sinks/Out1',              [sub '/u'],          'Position', [640 80 670 94]);

    add_line(sub, 'r/1',          'Sum/1',        'autorouting', 'on');
    add_line(sub, 'y/1',          'Sum/2',        'autorouting', 'on');
    add_line(sub, 'Sum/1',        'kc/1',         'autorouting', 'on');
    add_line(sub, 'kc/1',         'Integral/1',   'autorouting', 'on');
    add_line(sub, 'Integral/1',   'Derivative/1', 'autorouting', 'on');
    add_line(sub, 'Derivative/1', 'u/1',          'autorouting', 'on');

    % Mask the Real PID subsystem cleanly (exact masked block from Van de Vusse CSTR)
    msk = Simulink.Mask.create(sub);
    msk.Type = 'Real analog PID';
    msk.Display = sprintf('fprintf(''Real PID'');\nport_label(''input'',1,''r'');\nport_label(''input'',2,''y'');\nport_label(''output'',1,''u'');');
    msk.addParameter('Type', 'edit', 'Name', 'kc',    'Prompt', 'Proportional gain (kc):',    'Value', '1.89');
    msk.addParameter('Type', 'edit', 'Name', 'taui',  'Prompt', 'Integral time (taui):',      'Value', '1.23');
    msk.addParameter('Type', 'edit', 'Name', 'taud',  'Prompt', 'Derivative time (taud):',    'Value', '0.15');
    msk.addParameter('Type', 'edit', 'Name', 'alpha', 'Prompt', 'Filter factor (alpha):',     'Value', '0.1');
    msk.Initialization = sprintf('if taud > 0\n  numD = [taud 1];\n  denD = [alpha*taud 1];\nelse\n  numD = 1;\n  denD = 1;\nend');

    add_block('simulink/Continuous/Transfer Fcn', [mdl_real '/Process'],     'Position', [320 95 470 145], 'Numerator', '[-1.117 3.1472]', 'Denominator', '[1 4.6429 5.3821]', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/To Workspace',      [mdl_real '/setpoint'],    'Position', [170 15 230 43],  'VariableName', 'r', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl_real '/manipulated'], 'Position', [530 15 590 43],  'VariableName', 'u', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl_real '/output'],      'Position', [530 106 590 134],'VariableName', 'y', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',           [mdl_real '/Clock'],       'Position', [320 205 350 235]);
    add_block('simulink/Sinks/To Workspace',      [mdl_real '/time'],        'Position', [530 206 590 234],'VariableName', 't', 'SaveFormat', 'Array');

    add_line(mdl_real, 'step setpoint/1', 'Real PID/1',    'autorouting', 'on');
    add_line(mdl_real, 'step setpoint/1', 'setpoint/1',    'autorouting', 'on');
    add_line(mdl_real, 'Real PID/1',      'Process/1',     'autorouting', 'on');
    add_line(mdl_real, 'Real PID/1',      'manipulated/1', 'autorouting', 'on');
    add_line(mdl_real, 'Process/1',       'output/1',      'autorouting', 'on');
    add_feedback_line(mdl_real, 'Process/1', 'Real PID/2', 180, 22, -25);
    add_line(mdl_real, 'Clock/1',         'time/1',        'autorouting', 'on');

    save_system(mdl_real, fullfile(paths.models, [mdl_real '.slx']));
    export_slx_diagram(mdl_real, fullfile(paths.diagrams, 'diag_ex1_real_pid_masked.png'));
    export_slx_diagram(sub,      fullfile(paths.diagrams, 'diag_ex1_real_pid_unmasked.png'));

    %% 4. Simulate Closed-Loop Cases
    kc = 1.89; taui = 1.23; taud = 0.15; alpha = 0.10;

    % Case A: PI Baseline (taud = 0)
    assignin('base', 'P_vv', kc); assignin('base', 'I_vv', kc/taui); assignin('base', 'D_vv_pid', 0); assignin('base', 'N_vv', 100);
    o_def_pi = sim(mdl_def, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    t_pi = get_sig(o_def_pi, 't'); y_def_pi = get_sig(o_def_pi, 'y'); u_def_pi = get_sig(o_def_pi, 'u'); r_pi = get_sig(o_def_pi, 'r');

    set_param(sub, 'kc', num2str(kc), 'taui', num2str(taui), 'taud', '0', 'alpha', num2str(alpha));
    o_real_pi = sim(mdl_real, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    t_rpi = get_sig(o_real_pi, 't'); y_real_pi = get_sig(o_real_pi, 'y'); u_real_pi = get_sig(o_real_pi, 'u');
    pi_equiv_err = max(abs(interp_sig(t_rpi, y_real_pi, t_pi) - y_def_pi));

    % Case B: Default Parallel PID (taud = 0.15, N = 100) vs Real Analog Interacting PID (taud = 0.15, alpha = 0.1)
    assignin('base', 'P_vv', kc); assignin('base', 'I_vv', kc/taui); assignin('base', 'D_vv_pid', kc*taud); assignin('base', 'N_vv', 100);
    o_def_pid = sim(mdl_def, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.002');
    t_dp = get_sig(o_def_pid, 't'); y_dp = get_sig(o_def_pid, 'y'); u_dp = get_sig(o_def_pid, 'u');

    set_param(sub, 'kc', num2str(kc), 'taui', num2str(taui), 'taud', num2str(taud), 'alpha', num2str(alpha));
    o_real_pid = sim(mdl_real, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.002');
    t_rp = get_sig(o_real_pid, 't'); y_rp = get_sig(o_real_pid, 'y'); u_rp = get_sig(o_real_pid, 'u');

    % Case C: Equivalent Parallel PID matched to Interacting gain factor (1 + taud/taui) with same filter N = 1/(alpha*taud)
    f_int = 1 + taud/taui;
    assignin('base', 'P_vv', kc*f_int); assignin('base', 'I_vv', kc/taui); assignin('base', 'D_vv_pid', kc*taud*(1 - alpha*f_int)); assignin('base', 'N_vv', 1/(alpha*taud));
    o_eq_pid = sim(mdl_def, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.002');
    t_eq = get_sig(o_eq_pid, 't'); y_eq = get_sig(o_eq_pid, 'y'); u_eq = get_sig(o_eq_pid, 'u');

    % Restore nominal parameters on saved models
    assignin('base', 'P_vv', kc); assignin('base', 'I_vv', kc/taui); assignin('base', 'D_vv_pid', kc*taud); assignin('base', 'N_vv', 100);
    set_param(sub, 'kc', num2str(kc), 'taui', num2str(taui), 'taud', num2str(taud), 'alpha', num2str(alpha));
    save_system(mdl_def, fullfile(paths.models, [mdl_def '.slx']));
    save_system(mdl_real, fullfile(paths.models, [mdl_real '.slx']));

    % Compute closed-loop metrics
    i_pi   = stepinfo(y_def_pi(t_pi >= 1), t_pi(t_pi >= 1) - 1, 1);
    i_dp   = stepinfo(y_dp(t_dp >= 1),     t_dp(t_dp >= 1) - 1, 1);
    i_rp   = stepinfo(y_rp(t_rp >= 1),     t_rp(t_rp >= 1) - 1, 1);
    iae_pi = trapz(t_pi(t_pi >= 1), abs(1 - y_def_pi(t_pi >= 1)));
    iae_dp = trapz(t_dp(t_dp >= 1), abs(1 - y_dp(t_dp >= 1)));
    iae_rp = trapz(t_rp(t_rp >= 1), abs(1 - y_rp(t_rp >= 1)));

    % Plot Figure 2: Closed-Loop Default PID vs Real PID Comparison (Main Body)
    fig2 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [1 10 10 1], [0.98 0.98 1.02 1.02], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.45, 'DisplayName', '\pm2% Band');
    plot(ax1, t_pi, r_pi,     ':',  'Color', C.slate,   'LineWidth', 1.1, 'DisplayName', 'Setpoint r(t)');
    plot(ax1, t_pi, y_def_pi, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'Reference PI (\tau_D = 0)');
    plot(ax1, t_dp, y_dp,     '--', 'Color', C.teal,    'LineWidth', 1.5, 'DisplayName', 'Default Parallel PID (\tau_D = 0.15)');
    plot(ax1, t_rp, y_rp,     '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Real Analog PID (\tau_D = 0.15, \alpha = 0.1)');
    xlabel(ax1, 'Time t (min)'); ylabel(ax1, 'Output y (mol/L)');
    xlim(ax1, [0 10]); ylim(ax1, [-0.55 1.38]);
    title(ax1, '(a) Closed-Loop Output y(t) Comparison', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    plot(ax2, t_pi, u_def_pi, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'Reference PI (u_{max} = ' + string(round(max(u_def_pi),2)) + ')');
    plot(ax2, t_dp, u_dp,     '--', 'Color', C.teal,    'LineWidth', 1.4, 'DisplayName', 'Default PID, N=100 (u_{max} = ' + string(round(max(u_dp),1)) + ')');
    plot(ax2, t_rp, u_rp,     '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Real PID, \alpha=0.1 (u_{max} = ' + string(round(max(u_rp),1)) + ')');
    xlabel(ax2, 'Time t (min)'); ylabel(ax2, 'Manipulated Input u (min^{-1})');
    xlim(ax2, [0.8 6]); ylim(ax2, [-0.5 34]);
    title(ax2, '(b) Control Effort & Derivative Kick Mitigation', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.5);

    ax3 = nexttile; hold(ax3, 'on');
    fill(ax3, [1 5 5 1], [0.98 0.98 1.02 1.02], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.45, 'HandleVisibility', 'off');
    plot(ax3, t_pi, y_def_pi, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'PI Baseline');
    plot(ax3, t_dp, y_dp,     '--', 'Color', C.teal,    'LineWidth', 1.5, 'DisplayName', 'Default Parallel PID');
    plot(ax3, t_rp, y_rp,     '-',  'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Real Interacting PID');
    plot(ax3, t_eq, y_eq,     ':',  'Color', C.amber,   'LineWidth', 1.8, 'DisplayName', 'Algebraically Matched Parallel');
    yline(ax3, 0, '-', 'Color', C.slate, 'LineWidth', 0.7, 'HandleVisibility', 'off');
    xlabel(ax3, 'Time t (min)'); ylabel(ax3, 'Output y (mol/L)');
    xlim(ax3, [0.8 5.0]); ylim(ax3, [-0.55 1.32]);
    title(ax3, '(c) Transient Zoom & Interacting-Form Verification', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax4 = nexttile; hold(ax4, 'on');
    plot(ax4, t_pi, r_pi - y_def_pi, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', sprintf('PI (IAE = %.3f)', iae_pi));
    plot(ax4, t_dp, (t_dp>=1) - y_dp,'--', 'Color', C.teal,    'LineWidth', 1.5, 'DisplayName', sprintf('Default PID (IAE = %.3f)', iae_dp));
    plot(ax4, t_rp, (t_rp>=1) - y_rp,'-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', sprintf('Real PID (IAE = %.3f)', iae_rp));
    yline(ax4, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax4, 'Time t (min)'); ylabel(ax4, 'Tracking Error e(t) = r - y');
    xlim(ax4, [0.8 8.0]); ylim(ax4, [-0.35 1.55]);
    title(ax4, '(d) Tracking Error Evolution & IAE Performance', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(fig2, fullfile(paths.plots, 'fig_ex1_pid_comparison.png'));

    %% 4b. Extra Main-Body Figure: Controller Frequency-Response Roll-off & Disturbance Channel
    w_c = logspace(-1, 3, 600);
    s = tf('s');
    Gc_pi   = kc * (1 + 1/(taui*s));
    Gc_def  = kc + (kc/taui)/s + (kc*taud*100*s)/(s + 100);
    Gc_real = kc * ((taui*s + 1)/(taui*s)) * ((taud*s + 1)/(alpha*taud*s + 1));
    [mc_pi,   pc_pi]   = bode(Gc_pi,   w_c); mc_pi   = squeeze(mc_pi);
    [mc_def,  pc_def]  = bode(Gc_def,  w_c); mc_def  = squeeze(mc_def);
    [mc_real, pc_real] = bode(Gc_real, w_c); mc_real = squeeze(mc_real);

    % State-space disturbance channel (2nd column of B) vs manipulated channel (1st column)
    sys_ss_vv = ss(A_vv, B_vv, C_vv, D_vv);
    t_gd = linspace(0, 6, 1201)';
    y_ch = step(sys_ss_vv, t_gd); % size N x 1 x 2

    fig3 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [10 1000 1000 10], [0 0 42 42], C.fill_amber, 'EdgeColor', 'none', 'FaceAlpha', 0.25, 'DisplayName', 'High-Freq. Sensor Noise Band');
    semilogx(ax1, w_c, 20*log10(mc_pi),   ':',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'PI Baseline (\tau_D = 0)');
    semilogx(ax1, w_c, 20*log10(mc_def),  '--', 'Color', C.teal,    'LineWidth', 1.6, 'DisplayName', 'Default PID (N = 100)');
    semilogx(ax1, w_c, 20*log10(mc_real), '-',  'Color', C.crimson, 'LineWidth', 1.7, 'DisplayName', 'Real Analog PID (\alpha = 0.1)');
    set(ax1, 'XScale', 'log');
    xlabel(ax1, 'Frequency \omega (rad/min)'); ylabel(ax1, 'Controller Gain |G_c(j\omega)| (dB)');
    xlim(ax1, [0.1 1000]); ylim(ax1, [0 42]);
    title(ax1, '(a) Controller High-Frequency Gain Roll-Off', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    plot(ax2, t_gd, y_ch(:,1,1), '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Manipulated Channel u_1 (Non-Min-Phase)');
    plot(ax2, t_gd, y_ch(:,1,2), '--', 'Color', C.green,   'LineWidth', 1.7, 'DisplayName', 'Feed Disturbance Channel u_2 (Min-Phase)');
    yline(ax2, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (min)'); ylabel(ax2, 'Reactor Output y (mol/L)');
    xlim(ax2, [0 6]); ylim(ax2, [-0.15 0.65]);
    title(ax2, '(b) State-Space Multi-Input Channels (Col. 1 vs Col. 2)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);
    save_pub_fig(fig3, fullfile(paths.plots, 'fig_ex1_controller_bode.png'));

    %% 5. Appendix B Extensions: Alpha Sweep + Fig M2.12 Saturation & Transport Delay
    alphas = [0.02, 0.05, 0.10, 0.25, 0.50];
    res_alpha = cell(numel(alphas), 1);
    for k = 1:numel(alphas)
        set_param(sub, 'kc', num2str(kc), 'taui', num2str(taui), 'taud', num2str(taud), 'alpha', num2str(alphas(k)));
        oo = sim(mdl_real, 'StartTime', '0', 'StopTime', '8', 'MaxStep', '0.002');
        res_alpha{k} = struct('t', get_sig(oo,'t'), 'y', get_sig(oo,'y'), 'u', get_sig(oo,'u'));
    end
    set_param(sub, 'kc', num2str(kc), 'taui', num2str(taui), 'taud', num2str(taud), 'alpha', num2str(alpha));
    close_system(mdl_def, 0);
    close_system(mdl_real, 0);

    % Build Fig M2.12 model (Saturation + Transport Delay on Van de Vusse CSTR)
    mdl_sd = 'mdl_ex1_sat_delay';
    if bdIsLoaded(mdl_sd), close_system(mdl_sd, 0); end
    new_system(mdl_sd); load_system(mdl_sd);
    set_param(mdl_sd, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-6', 'AbsTol', '1e-8');

    assignin('base', 'u_sat_hi', 2.2);
    assignin('base', 'u_sat_lo', 0.0);
    assignin('base', 'td_vv', 0.0);

    add_block('simulink/Sources/Step',                [mdl_sd '/step setpoint'],  'Position', [25 100 60 130],   'Time', '1', 'Before', '0', 'After', '1');
    add_block('simulink/Math Operations/Sum',         [mdl_sd '/Sum'],            'Position', [105 103 130 133], 'IconShape', 'rectangular', 'Inputs', '+-');
    add_block('simulink/Continuous/PID Controller',   [mdl_sd '/PID Controller'], 'Position', [175 97 230 137],  'Form', 'Parallel', 'P', num2str(kc), 'I', num2str(kc/taui), 'D', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Discontinuities/Saturation',  [mdl_sd '/Saturation'],     'Position', [270 102 308 132], 'UpperLimit', 'u_sat_hi', 'LowerLimit', 'u_sat_lo', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn',     [mdl_sd '/Process'],        'Position', [355 92 505 142],  'Numerator', '[-1.117 3.1472]', 'Denominator', '[1 4.6429 5.3821]', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transport Delay',  [mdl_sd '/Transport Delay'],'Position', [355 185 405 220], 'Orientation', 'left', 'DelayTime', 'td_vv');
    add_block('simulink/Sinks/To Workspace',          [mdl_sd '/manipulated'],    'Position', [565 15 625 43],   'VariableName', 'u', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',          [mdl_sd '/output'],         'Position', [565 103 625 131], 'VariableName', 'y', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',               [mdl_sd '/Clock'],          'Position', [175 245 205 275]);
    add_block('simulink/Sinks/To Workspace',          [mdl_sd '/time'],           'Position', [565 246 625 274], 'VariableName', 't', 'SaveFormat', 'Array');

    add_line(mdl_sd, 'step setpoint/1',  'Sum/1',             'autorouting', 'on');
    add_line(mdl_sd, 'Sum/1',            'PID Controller/1',  'autorouting', 'on');
    add_line(mdl_sd, 'PID Controller/1', 'Saturation/1',      'autorouting', 'on');
    add_line(mdl_sd, 'Saturation/1',     'Process/1',         'autorouting', 'on');
    add_line(mdl_sd, 'Saturation/1',     'manipulated/1',     'autorouting', 'on');
    add_line(mdl_sd, 'Process/1',        'output/1',          'autorouting', 'on');
    add_line(mdl_sd, 'Process/1',        'Transport Delay/1', 'autorouting', 'on');
    add_line(mdl_sd, 'Transport Delay/1','Sum/2',             'autorouting', 'on');
    add_line(mdl_sd, 'Clock/1',          'time/1',            'autorouting', 'on');

    save_system(mdl_sd, fullfile(paths.models, [mdl_sd '.slx']));
    export_slx_diagram(mdl_sd, fullfile(paths.diagrams, 'diag_ex1_sat_delay.png'));

    % Run saturation comparison (td = 0)
    sat_limits = [100, 2.2, 1.9];
    res_sat = cell(numel(sat_limits), 1);
    assignin('base', 'td_vv', 0.0);
    for k = 1:numel(sat_limits)
        assignin('base', 'u_sat_hi', sat_limits(k));
        oo = sim(mdl_sd, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
        res_sat{k} = struct('t', get_sig(oo,'t'), 'y', get_sig(oo,'y'), 'u', get_sig(oo,'u'));
    end

    % Run transport delay comparison (unconstrained saturation)
    delays = [0.0, 0.15, 0.30, 0.45];
    res_td = cell(numel(delays), 1);
    assignin('base', 'u_sat_hi', 100);
    for k = 1:numel(delays)
        assignin('base', 'td_vv', delays(k));
        oo = sim(mdl_sd, 'StartTime', '0', 'StopTime', '12', 'MaxStep', '0.005');
        res_td{k} = struct('t', get_sig(oo,'t'), 'y', get_sig(oo,'y'), 'u', get_sig(oo,'u'));
    end
    assignin('base', 'u_sat_hi', 2.2); assignin('base', 'td_vv', 0.15);
    save_system(mdl_sd, fullfile(paths.models, [mdl_sd '.slx']));
    close_system(mdl_sd, 0);

    % Plot Extended Analysis Figure: Van de Vusse CSTR
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    cols5 = {C.navy, C.teal, C.crimson, C.amber, C.purple};

    ax1 = nexttile; hold(ax1, 'on');
    for k = 1:numel(alphas)
        plot(ax1, res_alpha{k}.t, res_alpha{k}.y, 'Color', cols5{k}, 'LineWidth', 1.4, 'DisplayName', sprintf('\\alpha = %.2f', alphas(k)));
    end
    xlabel(ax1, 'Time t (min)'); ylabel(ax1, 'Output y (mol/L)');
    xlim(ax1, [0.8 7]); ylim(ax1, [-0.55 1.35]);
    title(ax1, '(a) Real PID Filter Parameter \alpha Sweep (y)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    ax2 = nexttile; hold(ax2, 'on');
    u_peaks = cellfun(@(s) max(s.u), res_alpha);
    y_unders = cellfun(@(s) min(s.y), res_alpha);
    yyaxis(ax2, 'left');
    plot(ax2, alphas, u_peaks, '-o', 'Color', C.crimson, 'MarkerFaceColor', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Peak Control u_{max}');
    ylabel(ax2, 'Peak Control Effort u_{max} (min^{-1})'); ax2.YColor = C.crimson;
    yyaxis(ax2, 'right');
    plot(ax2, alphas, abs(y_unders), '--s', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'LineWidth', 1.6, 'DisplayName', 'Max Inverse Undershoot |y_{min}|');
    ylabel(ax2, 'Max Undershoot |y_{min}| (mol/L)'); ax2.YColor = C.navy;
    xlabel(ax2, 'Derivative Filter Factor \alpha');
    title(ax2, '(b) Kick Attenuation vs. Inverse Undershoot', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    ax3 = nexttile; hold(ax3, 'on');
    sat_lbls = {'Unconstrained', 'Saturated [0, 2.2]', 'Saturated [0, 1.9]'};
    sat_cols = {C.navy, C.amber, C.crimson};
    for k = 1:numel(sat_limits)
        plot(ax3, res_sat{k}.t, res_sat{k}.y, 'Color', sat_cols{k}, 'LineWidth', 1.5, 'DisplayName', sat_lbls{k});
    end
    xlabel(ax3, 'Time t (min)'); ylabel(ax3, 'Output y (mol/L)');
    xlim(ax3, [0.8 10]); ylim(ax3, [-0.35 1.25]);
    title(ax3, '(c) Actuator Saturation Effect (Fig. M2.12 Extension)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    ax4 = nexttile; hold(ax4, 'on');
    td_cols = {C.navy, C.teal, C.amber, C.crimson};
    for k = 1:numel(delays)
        plot(ax4, res_td{k}.t, res_td{k}.y, 'Color', td_cols{k}, 'LineWidth', 1.45, 'DisplayName', sprintf('\\theta = %.2f min', delays(k)));
    end
    xlabel(ax4, 'Time t (min)'); ylabel(ax4, 'Output y (mol/L)');
    xlim(ax4, [0.8 12]); ylim(ax4, [-0.6 1.85]);
    title(ax4, '(d) Measurement Transport Delay \theta Sweep', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_ex1_extensions.png'));

    %% Save Verified Metrics
    metrics.ol_tf_ss_max_diff      = max(ol_diff);
    metrics.ol_ss_num              = num_ss;
    metrics.ol_ss_den              = den_ss;
    metrics.ol_inverse_min         = y_min_ol;
    metrics.ol_inverse_tmin        = t_min_ol;
    metrics.ol_steady_state        = y_ss_final;
    metrics.pi_equiv_max_diff      = pi_equiv_err;
    metrics.pi_overshoot_pct       = i_pi.Overshoot;
    metrics.pi_settling_min        = i_pi.SettlingTime;
    metrics.pi_undershoot          = min(y_def_pi);
    metrics.pi_u_peak              = max(u_def_pi);
    metrics.pi_iae                 = iae_pi;
    metrics.def_pid_overshoot_pct  = i_dp.Overshoot;
    metrics.def_pid_settling_min   = i_dp.SettlingTime;
    metrics.def_pid_undershoot     = min(y_dp);
    metrics.def_pid_u_peak         = max(u_dp);
    metrics.def_pid_iae            = iae_dp;
    metrics.real_pid_overshoot_pct = i_rp.Overshoot;
    metrics.real_pid_settling_min  = i_rp.SettlingTime;
    metrics.real_pid_undershoot    = min(y_rp);
    metrics.real_pid_u_peak        = max(u_rp);
    metrics.real_pid_iae           = iae_rp;
    metrics.alpha_sweep_u_peaks    = u_peaks;
    fprintf('  Done! OL TF-SS max diff=%.3e | PI OS=%.2f%% | DefPID OS=%.2f%% u_max=%.1f | RealPID OS=%.2f%% u_max=%.1f\n', ...
        max(ol_diff), i_pi.Overshoot, i_dp.Overshoot, max(u_dp), i_rp.Overshoot, max(u_rp));
end
