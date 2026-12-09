function metrics = sim08_dc_servo_motor(paths, C)
% SIM08_DC_SERVO_MOTOR  Chapter 8.2 — Case Study II (Third-Order System)
% Electromechanical DC Servo Motor Position Control with Armature Inductance:
%   Ra = 2.0 ohm, La = 0.5 H (nominal), J = 0.02 kg*m^2, b = 0.05 N*m*s/rad,
%   Kt = 0.5 N*m/A, Kb = 0.5 V*s/rad.
%   Exact 3rd-order: G3(s) = Kt / (s * [(La*s + Ra)*(J*s + b) + Kt*Kb])
%   Reduced 2nd-order (La=0): G2(s) = Kt / (s * [Ra*(J*s + b) + Kt*Kb])
% Covers:
%   1. 3rd-order vs 2nd-order closed-loop proportional comparison & Routh-Hurwitz
%      instability cliff (Kp_crit = 4.55 where 2nd-order falsely predicts stability!)
%   2. Inductance La sensitivity & physical armature current ia(t)
%   3. Closed-loop PID tuning + step load torque disturbance rejection + +/-12V
%      armature voltage saturation & back-calculation anti-windup
%   4. Extension (Appendix B): Root locus, Bode stability margins, and tau_e/tau_m
%      order-reduction error curve.

    fprintf('\n=== [Ch.8.2] Running Case Study II: 3rd-Order DC Servo Position Control ===\n');
    metrics = struct();

    Ra = 2.0; La_nom = 0.5; J = 0.02; b = 0.05; Kt = 0.5; Kb = 0.5;
    assignin('base', 'Ra_cs2', Ra);
    assignin('base', 'La_cs2', La_nom);
    assignin('base', 'J_cs2',  J);
    assignin('base', 'b_cs2',  b);
    assignin('base', 'Kt_cs2', Kt);
    assignin('base', 'Kb_cs2', Kb);
    assignin('base', 'Kp_cs2', 1.5);

    % Analytical open-loop plants
    G3_ol = tf(Kt, [La_nom*J, La_nom*b + Ra*J, Ra*b + Kt*Kb, 0]);
    G2_ol = tf(Kt, [Ra*J, Ra*b + Kt*Kb, 0]);
    % Analytical Routh-Hurwitz critical proportional gain for 3rd-order system:
    % a3*s^3 + a2*s^2 + a1*s + Kt*Kp = 0 => Kp_crit = (a2 * a1) / (a3 * Kt)
    a3 = La_nom*J; a2 = La_nom*b + Ra*J; a1 = Ra*b + Kt*Kb;
    Kp_crit = (a2 * a1) / (a3 * Kt); % Exact = 4.55

    %% 1. Model 1: Physical 3rd-Order DC Servo vs Reduced 2nd-Order Side-by-Side
    mdl1 = 'mdl_cs2_order_comp';
    if bdIsLoaded(mdl1), close_system(mdl1, 0); end
    new_system(mdl1); load_system(mdl1);
    set_param(mdl1, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10');

    add_block('simulink/Sources/Step',            [mdl1 '/Ref Angle'],    'Position', [20 115 55 145],   'Time', '0', 'Before', '0', 'After', '1');
    % Upper Branch: Full 3rd-Order Physical Electromechanical Model (clean NamePlacement & non-crossing loops)
    add_block('simulink/Math Operations/Sum',     [mdl1 '/PosErr3'],      'Position', [100 60 122 82],   'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',    [mdl1 '/Kp_3rd'],       'Position', [150 52 200 88],   'Gain', 'Kp_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',     [mdl1 '/VoltSum'],      'Position', [235 60 257 82],   'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Continuous/Transfer Fcn', [mdl1 '/Armature RL'],  'Position', [290 48 400 92],   'Numerator', '[1]', 'Denominator', '[La_cs2 Ra_cs2]', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',    [mdl1 '/Kt'],           'Position', [435 52 480 88],   'Gain', 'Kt_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn', [mdl1 '/Rotor Jb'],     'Position', [515 48 615 92],   'Numerator', '[1]', 'Denominator', '[J_cs2 b_cs2]', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',   [mdl1 '/Angle Int'],    'Position', [655 55 690 85],   'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',    [mdl1 '/Back EMF Kb'],  'Position', [430 122 490 154], 'Orientation', 'left', 'Gain', 'Kb_cs2');

    % Lower Branch: Reduced 2nd-Order Approximation (La = 0)
    add_block('simulink/Math Operations/Sum',     [mdl1 '/PosErr2'],      'Position', [100 230 122 252], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',    [mdl1 '/Kp_2nd'],       'Position', [150 222 200 258], 'Gain', 'Kp_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn', [mdl1 '/Reduced 2nd'],  'Position', [290 217 510 263], 'Numerator', '[Kt_cs2]', 'Denominator', '[Ra_cs2*J_cs2 (Ra_cs2*b_cs2+Kt_cs2*Kb_cs2) 0]', 'NamePlacement', 'alternate');

    % Outputs
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/th3_out'],      'Position', [745 56 805 84],   'VariableName', 'th3', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/ia_out'],       'Position', [430 -25 490 3],   'VariableName', 'ia',  'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/th2_out'],      'Position', [745 226 805 254], 'VariableName', 'th2', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',           [mdl1 '/Clock'],        'Position', [560 305 590 335]);
    add_block('simulink/Sinks/To Workspace',      [mdl1 '/t_out'],        'Position', [745 306 805 334], 'VariableName', 't',   'SaveFormat', 'Array');

    add_line(mdl1, 'Ref Angle/1',   'PosErr3/1',     'autorouting', 'on');
    add_line(mdl1, 'PosErr3/1',     'Kp_3rd/1',      'autorouting', 'on');
    add_line(mdl1, 'Kp_3rd/1',      'VoltSum/1',     'autorouting', 'on');
    add_line(mdl1, 'VoltSum/1',     'Armature RL/1', 'autorouting', 'on');
    hia = add_line(mdl1, 'Armature RL/1', 'Kt/1',    'autorouting', 'on'); set_param(hia, 'Name', 'i_a');
    add_line(mdl1, 'Armature RL/1', 'ia_out/1',      'autorouting', 'on');
    add_line(mdl1, 'Kt/1',          'Rotor Jb/1',    'autorouting', 'on');
    hw = add_line(mdl1, 'Rotor Jb/1','Angle Int/1',  'autorouting', 'on'); set_param(hw, 'Name', 'w');
    add_line(mdl1, 'Rotor Jb/1',    'Back EMF Kb/1', 'autorouting', 'smart');
    add_line(mdl1, 'Back EMF Kb/1', 'VoltSum/2',     'autorouting', 'smart');
    add_line(mdl1, 'Angle Int/1',   'th3_out/1',     'autorouting', 'smart');
    add_feedback_line(mdl1, 'Angle Int/1', 'PosErr3/2', 184, 22, 0);

    add_line(mdl1, 'Ref Angle/1',   'PosErr2/1',     'autorouting', 'smart');
    add_line(mdl1, 'PosErr2/1',     'Kp_2nd/1',      'autorouting', 'smart');
    add_line(mdl1, 'Kp_2nd/1',      'Reduced 2nd/1', 'autorouting', 'smart');
    add_line(mdl1, 'Reduced 2nd/1', 'th2_out/1',     'autorouting', 'smart');
    add_feedback_line(mdl1, 'Reduced 2nd/1', 'PosErr2/2', 286, 22, 0);
    add_line(mdl1, 'Clock/1',       't_out/1',       'autorouting', 'on');

    save_system(mdl1, fullfile(paths.models, [mdl1 '.slx']));
    export_slx_diagram(mdl1, fullfile(paths.diagrams, 'diag_cs2_order_comp.png'));

    % Run proportional comparisons: Kp = 1.5, 3.5, 4.55 (critical), 5.0 (unstable 3rd-order!)
    Kp_cases = [1.5, 3.5, Kp_crit, 5.0];
    res_kp = cell(numel(Kp_cases), 1);
    for k = 1:numel(Kp_cases)
        assignin('base', 'Kp_cs2', Kp_cases(k));
        assignin('base', 'La_cs2', La_nom);
        tstop = '6';
        if Kp_cases(k) >= 4.5, tstop = '5'; end
        oo = sim(mdl1, 'StartTime', '0', 'StopTime', tstop, 'MaxStep', '0.002');
        res_kp{k} = struct('t', get_sig(oo,'t'), 'th3', get_sig(oo,'th3'), 'th2', get_sig(oo,'th2'), 'ia', get_sig(oo,'ia'));
    end

    % Inductance sweep at Kp = 2.5: La in {0.02, 0.10, 0.50, 1.00} H
    La_list = [0.02, 0.10, 0.50, 1.00];
    res_la = cell(numel(La_list), 1);
    assignin('base', 'Kp_cs2', 2.5);
    for k = 1:numel(La_list)
        assignin('base', 'La_cs2', La_list(k));
        oo = sim(mdl1, 'StartTime', '0', 'StopTime', '5', 'MaxStep', '0.002');
        res_la{k} = struct('t', get_sig(oo,'t'), 'th3', get_sig(oo,'th3'), 'th2', get_sig(oo,'th2'), 'ia', get_sig(oo,'ia'));
    end
    assignin('base', 'La_cs2', La_nom); assignin('base', 'Kp_cs2', 1.5);
    save_system(mdl1, fullfile(paths.models, [mdl1 '.slx']));
    close_system(mdl1, 0);

    %% 2. Model 2: Closed-Loop 3rd-Order DC Servo with Tuned Filtered PID, Load Torque & +/-12V Saturation + Anti-Windup
    % Design clean well-damped filtered PID via pidtune (target bandwidth ~4.5 rad/s, 65 deg PM)
    opts_pid = pidtuneOptions('PhaseMargin', 68);
    C_pid = pidtune(G3_ol, 'PIDF', 3.5, opts_pid);
    Kp_pid = C_pid.Kp; Ki_pid = C_pid.Ki; Kd_pid = C_pid.Kd; Tf_pid = max(C_pid.Tf, 0.02);

    mdl2 = 'mdl_cs2_pid_sat';
    if bdIsLoaded(mdl2), close_system(mdl2, 0); end
    new_system(mdl2); load_system(mdl2);
    set_param(mdl2, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-7', 'AbsTol', '1e-9');

    assignin('base', 'ref_amp_cs2',  1.0);
    assignin('base', 'TL_amp_cs2',   0.2);
    assignin('base', 'Kp_pid_cs2',   Kp_pid);
    assignin('base', 'Ki_pid_cs2',   Ki_pid);
    assignin('base', 'Kd_pid_cs2',   Kd_pid);
    assignin('base', 'Tf_pid_cs2',   Tf_pid);
    assignin('base', 'Kb_aw_cs2',    0.0);
    assignin('base', 'Vsat_cs2',     12.0);

    % Clean P (top), Filtered D (middle), and I + Anti-Windup (bottom) — ZERO crossings!
    add_block('simulink/Sources/Step',               [mdl2 '/Ref Angle'],  'Position', [15 100 50 130],   'Time', '0', 'Before', '0', 'After', 'ref_amp_cs2');
    add_block('simulink/Math Operations/Sum',        [mdl2 '/ErrSum'],     'Position', [85 105 107 127],  'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',       [mdl2 '/Kp'],         'Position', [175 25 230 58],   'Gain', 'Kp_pid_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Transfer Fcn',    [mdl2 '/Filt Deriv'], 'Position', [155 95 275 135],  'Numerator', '[Kd_pid_cs2 0]', 'Denominator', '[Tf_pid_cs2 1]', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',       [mdl2 '/Ki'],         'Position', [145 170 195 202], 'Gain', 'Ki_pid_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',        [mdl2 '/IntSum'],     'Position', [225 175 247 197], 'IconShape', 'round', 'Inputs', '|++');
    add_block('simulink/Continuous/Integrator',      [mdl2 '/Int_I'],      'Position', [275 170 310 200], 'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',        [mdl2 '/PIDSum'],     'Position', [340 85 365 145],  'IconShape', 'rectangular', 'Inputs', '+++');
    add_block('simulink/Discontinuities/Saturation', [mdl2 '/Volt Sat'],   'Position', [405 100 445 130], 'UpperLimit', 'Vsat_cs2', 'LowerLimit', '-Vsat_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',        [mdl2 '/AwDiff'],     'Position', [414 235 436 257], 'Orientation', 'left', 'IconShape', 'round', 'Inputs', '-+|');
    add_block('simulink/Math Operations/Gain',       [mdl2 '/Kb_aw'],      'Position', [290 231 350 261], 'Orientation', 'left', 'Gain', 'Kb_aw_cs2');
    % 3rd-Order DC Motor with Load Torque Disturbance
    add_block('simulink/Math Operations/Sum',        [mdl2 '/VoltSum'],    'Position', [490 105 512 127], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Continuous/Transfer Fcn',    [mdl2 '/Armature RL'],'Position', [540 93 635 137],  'Numerator', '[1]', 'Denominator', '[La_cs2 Ra_cs2]', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',       [mdl2 '/Kt'],         'Position', [665 97 710 133],  'Gain', 'Kt_cs2', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Step',               [mdl2 '/Load Torque'],'Position', [740 10 775 40],   'Orientation', 'down', 'Time', '4.0', 'Before', '0', 'After', 'TL_amp_cs2');
    add_block('simulink/Math Operations/Sum',        [mdl2 '/TorqSum'],    'Position', [747 105 769 127], 'IconShape', 'round', 'Inputs', '-+|');
    add_block('simulink/Continuous/Transfer Fcn',    [mdl2 '/Rotor Jb'],   'Position', [800 93 890 137],  'Numerator', '[1]', 'Denominator', '[J_cs2 b_cs2]', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',      [mdl2 '/Angle Int'],  'Position', [925 100 960 130], 'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',       [mdl2 '/Back EMF Kb'],'Position', [665 180 725 212], 'Orientation', 'left', 'Gain', 'Kb_cs2');
    % Sinks
    add_block('simulink/Sinks/To Workspace',         [mdl2 '/th_out'],     'Position', [1010 101 1065 129],'VariableName', 'th', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',         [mdl2 '/va_out'],     'Position', [500 10 555 38],   'VariableName', 'va', 'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',         [mdl2 '/ia_out'],     'Position', [660 10 715 38],   'VariableName', 'ia', 'SaveFormat', 'Array');
    add_block('simulink/Sources/Clock',              [mdl2 '/Clock'],      'Position', [845 315 875 345]);
    add_block('simulink/Sinks/To Workspace',         [mdl2 '/t_out'],      'Position', [1010 316 1065 344],'VariableName', 't',  'SaveFormat', 'Array');

    add_line(mdl2, 'Ref Angle/1',   'ErrSum/1',     'autorouting', 'on');
    add_line(mdl2, 'ErrSum/1',      'Kp/1',         'autorouting', 'on');
    add_line(mdl2, 'ErrSum/1',      'Ki/1',         'autorouting', 'on');
    add_line(mdl2, 'ErrSum/1',      'Filt Deriv/1', 'autorouting', 'on');
    add_line(mdl2, 'Ki/1',          'IntSum/1',     'autorouting', 'smart');
    add_line(mdl2, 'Kb_aw/1',       'IntSum/2',     'autorouting', 'smart');
    add_line(mdl2, 'IntSum/1',      'Int_I/1',      'autorouting', 'smart');
    add_line(mdl2, 'Kp/1',          'PIDSum/1',     'autorouting', 'smart');
    add_line(mdl2, 'Filt Deriv/1',  'PIDSum/2',     'autorouting', 'smart');
    add_line(mdl2, 'Int_I/1',       'PIDSum/3',     'autorouting', 'smart');
    add_line(mdl2, 'PIDSum/1',      'Volt Sat/1',   'autorouting', 'smart');
    add_line(mdl2, 'PIDSum/1',      'AwDiff/1',     'autorouting', 'smart');
    add_line(mdl2, 'Volt Sat/1',    'AwDiff/2',     'autorouting', 'smart');
    add_line(mdl2, 'AwDiff/1',      'Kb_aw/1',      'autorouting', 'smart');
    add_line(mdl2, 'Volt Sat/1',    'VoltSum/1',    'autorouting', 'smart');
    add_line(mdl2, 'Volt Sat/1',    'va_out/1',     'autorouting', 'smart');
    add_line(mdl2, 'VoltSum/1',     'Armature RL/1','autorouting', 'smart');
    add_line(mdl2, 'Armature RL/1', 'Kt/1',         'autorouting', 'smart');
    add_line(mdl2, 'Armature RL/1', 'ia_out/1',     'autorouting', 'smart');
    add_line(mdl2, 'Load Torque/1', 'TorqSum/1',    'autorouting', 'smart');
    add_line(mdl2, 'Kt/1',          'TorqSum/2',    'autorouting', 'smart');
    add_line(mdl2, 'TorqSum/1',     'Rotor Jb/1',   'autorouting', 'smart');
    add_line(mdl2, 'Rotor Jb/1',    'Angle Int/1',  'autorouting', 'smart');
    add_line(mdl2, 'Rotor Jb/1',    'Back EMF Kb/1','autorouting', 'smart');
    add_line(mdl2, 'Back EMF Kb/1', 'VoltSum/2',    'autorouting', 'smart');
    add_line(mdl2, 'Angle Int/1',   'th_out/1',     'autorouting', 'smart');
    % Clean non-crossing outer position feedback along y = 290
    add_feedback_line(mdl2, 'Angle Int/1', 'ErrSum/2', 290, 22, 0);
    add_line(mdl2, 'Clock/1',       't_out/1',      'autorouting', 'smart');

    save_system(mdl2, fullfile(paths.models, [mdl2 '.slx']));
    export_slx_diagram(mdl2, fullfile(paths.diagrams, 'diag_cs2_pid_sat.png'));

    % Run A: Unit step tracking (ref = 1 rad) + Load Torque Disturbance at t=4s: P-only vs PID
    assignin('base', 'ref_amp_cs2', 1.0); assignin('base', 'TL_amp_cs2', 0.20); assignin('base', 'Vsat_cs2', 1e4); assignin('base', 'Kb_aw_cs2', 0);
    % P-only (Kp=2.0, Ki=0, Kd=0)
    assignin('base', 'Kp_pid_cs2', 2.0); assignin('base', 'Ki_pid_cs2', 0); assignin('base', 'Kd_pid_cs2', 0);
    o_p_dist = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    % Tuned PIDF
    assignin('base', 'Kp_pid_cs2', Kp_pid); assignin('base', 'Ki_pid_cs2', Ki_pid); assignin('base', 'Kd_pid_cs2', Kd_pid);
    o_pid_dist = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');

    % Run B: Large step (ref = 6 rad, TL = 0) under +/-12V Voltage Saturation: Linear vs Windup vs Anti-Windup
    assignin('base', 'ref_amp_cs2', 6.0); assignin('base', 'TL_amp_cs2', 0.0);
    assignin('base', 'Vsat_cs2', 1e4);  assignin('base', 'Kb_aw_cs2', 0.0);
    o_sat_lin = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    assignin('base', 'Vsat_cs2', 12.0); assignin('base', 'Kb_aw_cs2', 0.0);
    o_sat_wu  = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');
    assignin('base', 'Vsat_cs2', 12.0); assignin('base', 'Kb_aw_cs2', 4.0);
    o_sat_aw  = sim(mdl2, 'StartTime', '0', 'StopTime', '10', 'MaxStep', '0.005');

    % Restore nominal & close
    assignin('base', 'ref_amp_cs2', 1.0); assignin('base', 'TL_amp_cs2', 0.2);
    assignin('base', 'Vsat_cs2', 12.0);   assignin('base', 'Kb_aw_cs2', 4.0);
    save_system(mdl2, fullfile(paths.models, [mdl2 '.slx']));
    close_system(mdl2, 0);

    %% 3. Main-Body Plot 1: 3rd-Order vs 2nd-Order Reduction & Routh Instability Cliff
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, res_kp{1}.t, res_kp{1}.th3, '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', '3rd-Order (K_p = 1.5)');
    plot(ax1, res_kp{1}.t, res_kp{1}.th2, '--', 'Color', C.teal,    'LineWidth', 1.4, 'DisplayName', '2nd-Order (K_p = 1.5)');
    plot(ax1, res_kp{2}.t, res_kp{2}.th3, '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', '3rd-Order (K_p = 3.5)');
    plot(ax1, res_kp{2}.t, res_kp{2}.th2, ':',  'Color', C.amber,   'LineWidth', 1.6, 'DisplayName', '2nd-Order (K_p = 3.5)');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Shaft Angle \theta (rad)');
    xlim(ax1, [0 6]); ylim(ax1, [-0.1 2.05]);
    title(ax1, '(a) 3rd-Order vs. 2nd-Order Tracking (K_p = 1.5, 3.5)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.3);

    ax2 = nexttile; hold(ax2, 'on');
    plot(ax2, res_kp{3}.t, res_kp{3}.th2, ':',  'Color', C.slate,   'LineWidth', 1.5, 'DisplayName', '2nd-Order (K_p = 4.55, Stable!)');
    plot(ax2, res_kp{3}.t, res_kp{3}.th3, '-',  'Color', C.navy,    'LineWidth', 1.6, 'DisplayName', '3rd-Order (K_p = 4.55, Marginal)');
    plot(ax2, res_kp{4}.t, res_kp{4}.th3, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', '3rd-Order (K_p = 5.0, Unstable)');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Shaft Angle \theta (rad)');
    xlim(ax2, [0 5]); ylim(ax2, [-1.5 3.8]);
    title(ax2, '(b) Routh Stability Cliff at K_{p,crit} = 4.55', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.3);

    ax3 = nexttile; hold(ax3, 'on');
    la_cols = {C.green, C.teal, C.navy, C.crimson};
    plot(ax3, res_la{1}.t, res_la{1}.th2, ':', 'Color', C.slate, 'LineWidth', 1.4, 'DisplayName', '2nd-Order (L_a = 0)');
    for k = 1:numel(La_list)
        plot(ax3, res_la{k}.t, res_la{k}.th3, 'Color', la_cols{k}, 'LineWidth', 1.5, 'DisplayName', sprintf('L_a = %.2f H (\\tau_e = %.2f s)', La_list(k), La_list(k)/Ra));
    end
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, 'Shaft Angle \theta (rad)');
    xlim(ax3, [0 5]); ylim(ax3, [-0.1 2.15]);
    title(ax3, '(c) Armature Inductance Sensitivity (K_p = 2.5)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.2);

    ax4 = nexttile; hold(ax4, 'on');
    plot(ax4, res_kp{1}.t, res_kp{1}.ia, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'i_a(t), K_p = 1.5');
    plot(ax4, res_kp{2}.t, res_kp{2}.ia, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'i_a(t), K_p = 3.5');
    yline(ax4, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, 'Armature Current i_a (A)');
    xlim(ax4, [0 6]);
    title(ax4, '(d) 3rd-Order Physical Armature Current Transient', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8);

    save_pub_fig(fig1, fullfile(paths.plots, 'fig_cs2_order_reduction.png'));

    %% 4. Main-Body Plot 2: PID Disturbance Rejection & +/-12V Saturation Anti-Windup
    fig2 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    t_pd = get_sig(o_p_dist,'t');   y_pd = get_sig(o_p_dist,'th');
    t_id = get_sig(o_pid_dist,'t'); y_id = get_sig(o_pid_dist,'th');
    t_sl = get_sig(o_sat_lin,'t');  y_sl = get_sig(o_sat_lin,'th');
    t_sw = get_sig(o_sat_wu,'t');   y_sw = get_sig(o_sat_wu,'th');  va_sw = get_sig(o_sat_wu,'va'); ia_sw = get_sig(o_sat_wu,'ia');
    t_sa = get_sig(o_sat_aw,'t');   y_sa = get_sig(o_sat_aw,'th');  va_sa = get_sig(o_sat_aw,'va'); ia_sa = get_sig(o_sat_aw,'ia');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [4 10 10 4], [-0.1 -0.1 1.45 1.45], C.fill_amber, 'EdgeColor', 'none', 'FaceAlpha', 0.25, 'DisplayName', 'Load Torque T_L = 0.2 N\cdotm');
    plot(ax1, t_pd, y_pd, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'P-Only (K_p = 2.0, Steady Droop)');
    plot(ax1, t_id, y_id, '-',  'Color', C.navy,    'LineWidth', 1.7, 'DisplayName', 'Tuned Filtered PID (Zero Droop)');
    yline(ax1, 1.0, ':', 'Color', C.slate, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Shaft Angle \theta (rad)');
    xlim(ax1, [0 10]); ylim(ax1, [-0.05 1.40]);
    title(ax1, '(a) Reference Tracking & Load Torque Rejection', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.3);

    ax2 = nexttile; hold(ax2, 'on');
    plot(ax2, t_sl, y_sl, ':',  'Color', C.slate,   'LineWidth', 1.5, 'DisplayName', 'Unconstrained Linear PID');
    plot(ax2, t_sw, y_sw, '--', 'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', 'Saturated \pm12 V (Windup)');
    plot(ax2, t_sa, y_sa, '-',  'Color', C.green,   'LineWidth', 1.7, 'DisplayName', 'Saturated \pm12 V + Anti-Windup');
    yline(ax2, 6.0, '-.', 'Color', C.navy, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Shaft Angle \theta (rad)');
    xlim(ax2, [0 10]); ylim(ax2, [-0.2 8.8]);
    title(ax2, '(b) Large Step (\theta_{ref} = 6 rad) Voltage Saturation', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.3);

    ax3 = nexttile; hold(ax3, 'on');
    fill(ax3, [0 10 10 0], [-12 -12 12 12], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.25, 'DisplayName', 'Supply Envelope \pm12 V');
    plot(ax3, t_sw, va_sw, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'V_a(t) — Windup');
    plot(ax3, t_sa, va_sa, '-',  'Color', C.green,   'LineWidth', 1.6, 'DisplayName', 'V_a(t) — Anti-Windup');
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, 'Armature Voltage V_a (V)');
    xlim(ax3, [0 10]); ylim(ax3, [-14 14]);
    title(ax3, '(c) Saturated Armature Voltage Profile', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.5);

    ax4 = nexttile; hold(ax4, 'on');
    plot(ax4, t_sw, ia_sw, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'i_a(t) — Windup');
    plot(ax4, t_sa, ia_sa, '-',  'Color', C.green,   'LineWidth', 1.6, 'DisplayName', 'i_a(t) — Anti-Windup');
    yline(ax4, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, 'Armature Current i_a (A)');
    xlim(ax4, [0 10]);
    title(ax4, '(d) Peak Current Moderation Under Anti-Windup', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.8);

    save_pub_fig(fig2, fullfile(paths.plots, 'fig_cs2_pid_antiwindup.png'));

    %% 5. Appendix B Extended Figure: Root Locus, Bode Margins & Order-Reduction Error Curve
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) Root Locus comparison (2nd-order vs 3rd-order)
    ax1 = nexttile; hold(ax1, 'on');
    k_vec = linspace(0, 8, 600);
    r3 = rlocus(G3_ol, k_vec);
    r2 = rlocus(G2_ol, k_vec);
    plot(ax1, real(r3.'), imag(r3.'), '-',  'Color', C.crimson, 'LineWidth', 1.5, 'HandleVisibility', 'off');
    plot(ax1, real(r2.'), imag(r2.'), '--', 'Color', C.navy,    'LineWidth', 1.4, 'HandleVisibility', 'off');
    plot(ax1, NaN, NaN, '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', '3rd-Order Root Locus');
    plot(ax1, NaN, NaN, '--', 'Color', C.navy,    'LineWidth', 1.4, 'DisplayName', '2nd-Order Root Locus');
    p3_ol = pole(G3_ol); p2_ol = pole(G2_ol);
    plot(ax1, real(p3_ol), imag(p3_ol), 'x', 'Color', C.crimson, 'MarkerSize', 8, 'LineWidth', 1.8, 'DisplayName', '3rd-Order Open-Loop Poles');
    plot(ax1, 0, sqrt(a1/a3), 'ko', 'MarkerFaceColor', C.amber, 'MarkerSize', 6, 'DisplayName', sprintf('j\\omega Crossing (K_p=%.2f)', Kp_crit));
    plot(ax1, 0, -sqrt(a1/a3), 'ko', 'MarkerFaceColor', C.amber, 'MarkerSize', 6, 'HandleVisibility', 'off');
    xline(ax1, 0, ':', 'Color', C.black, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xlabel(ax1, 'Real Axis \sigma (s^{-1})'); ylabel(ax1, 'Imaginary Axis j\omega (rad/s)');
    xlim(ax1, [-10 1.5]); ylim(ax1, [-7.5 7.5]);
    title(ax1, '(a) Root Locus: 2nd-Order vs. 3rd-Order Stability', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.2);

    % (b) Open-loop Bode Magnitude & Phase (with Kp=2.5)
    w_b = logspace(-1, 2, 500);
    [m3, p3] = bode(2.5*G3_ol, w_b); m3 = squeeze(m3); p3 = squeeze(p3);
    [m2, p2] = bode(2.5*G2_ol, w_b); m2 = squeeze(m2); p2 = squeeze(p2);
    [gm3, pm3] = margin(2.5*G3_ol);
    [gm2, pm2] = margin(2.5*G2_ol);

    ax2 = nexttile; hold(ax2, 'on');
    semilogx(ax2, w_b, 20*log10(m3), '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', sprintf('3rd-Order (GM=%.1f dB)', 20*log10(gm3)));
    semilogx(ax2, w_b, 20*log10(m2), '--', 'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', '2nd-Order (GM = \infty)');
    yline(ax2, 0, ':', 'Color', C.slate, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    set(ax2, 'XScale', 'log');
    xlabel(ax2, 'Frequency \omega (rad/s)'); ylabel(ax2, 'Open-Loop Magnitude (dB)');
    xlim(ax2, [0.1 100]); ylim(ax2, [-60 35]);
    title(ax2, '(b) Open-Loop Bode Magnitude (K_p = 2.5)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.5);

    ax3 = nexttile; hold(ax3, 'on');
    semilogx(ax3, w_b, p3, '-',  'Color', C.crimson, 'LineWidth', 1.6, 'DisplayName', sprintf('3rd-Order (PM=%.1f^\\circ)', pm3));
    semilogx(ax3, w_b, p2, '--', 'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', sprintf('2nd-Order (PM=%.1f^\\circ)', pm2));
    yline(ax3, -180, ':', 'Color', C.crimson, 'LineWidth', 0.9, 'DisplayName', '-180^\circ Phase Limit');
    set(ax3, 'XScale', 'log');
    xlabel(ax3, 'Frequency \omega (rad/s)'); ylabel(ax3, 'Open-Loop Phase (deg)');
    xlim(ax3, [0.1 100]); ylim(ax3, [-275 -80]);
    title(ax3, '(c) Phase Roll-Off Comparison (-180^\circ vs -270^\circ)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.5);

    % (d) Order-reduction peak error vs time-constant ratio tau_e / tau_m
    tau_m = J / b; % Mechanical time constant = 0.40 s
    La_grid = logspace(-2.3, 0, 35);
    ratio_tau = (La_grid / Ra) / tau_m;
    err_order = zeros(size(La_grid));
    t_or = linspace(0, 6, 1200);
    y2_ref = step(feedback(2.0*G2_ol, 1), t_or);
    for k = 1:numel(La_grid)
        G3_k = tf(Kt, [La_grid(k)*J, La_grid(k)*b + Ra*J, Ra*b + Kt*Kb, 0]);
        y3_k = step(feedback(2.0*G3_k, 1), t_or);
        err_order(k) = max(abs(y3_k - y2_ref));
    end
    ax4 = nexttile; hold(ax4, 'on');
    fill(ax4, [0.01 0.1 0.1 0.01], [0 0 0.7 0.7], C.fill_teal, 'EdgeColor', 'none', 'FaceAlpha', 0.35, 'DisplayName', 'Safe Reduction (\tau_e/\tau_m < 0.1)');
    semilogx(ax4, ratio_tau, err_order, '-o', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'MarkerSize', 3.5, 'LineWidth', 1.6, 'DisplayName', 'Peak Error |y_{3rd} - y_{2nd}|');
    set(ax4, 'XScale', 'log');
    xlabel(ax4, 'Time-Constant Ratio \tau_e / \tau_m'); ylabel(ax4, 'Max Step Error (rad)');
    xlim(ax4, [min(ratio_tau) max(ratio_tau)]); ylim(ax4, [0 0.65]);
    title(ax4, '(d) Order-Reduction Error vs. \tau_e / \tau_m (K_p = 2.0)', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.5);

    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_cs2_freq_rootlocus.png'));

    %% Save Verified Metrics
    i_pid_t = stepinfo(feedback(C_pid * G3_ol, 1));
    i_wu_b  = stepinfo(y_sw, t_sw, 6.0);
    i_aw_b  = stepinfo(y_sa, t_sa, 6.0);
    metrics.Kp_crit_routh     = Kp_crit;
    metrics.w_crit_rad_s      = sqrt(a1 / a3);
    metrics.ol_poles_3rd      = pole(G3_ol).';
    metrics.ol_poles_2nd      = pole(G2_ol).';
    metrics.gm3_db_kp25       = 20*log10(gm3);
    metrics.pm3_deg_kp25      = pm3;
    metrics.pm2_deg_kp25      = pm2;
    metrics.pid_Kp            = Kp_pid;
    metrics.pid_Ki            = Ki_pid;
    metrics.pid_Kd            = Kd_pid;
    metrics.pid_Tf            = Tf_pid;
    metrics.pid_step_os_pct   = i_pid_t.Overshoot;
    metrics.pid_step_ts_s     = i_pid_t.SettlingTime;
    metrics.p_only_dist_ss    = y_pd(end);
    metrics.pid_dist_ss       = y_id(end);
    metrics.pid_dist_dip      = 1.0 - min(y_id(t_id >= 4));
    metrics.sat_wu_os_pct     = i_wu_b.Overshoot;
    metrics.sat_wu_ts_s       = i_wu_b.SettlingTime;
    metrics.sat_aw_os_pct     = i_aw_b.Overshoot;
    metrics.sat_aw_ts_s       = i_aw_b.SettlingTime;
    fprintf('  [Ch.8.2] Done! Kp_crit=%.2f | PID=[%.2f, %.2f, %.2f] OS=%.2f%% Ts=%.3fs | Sat AW OS %.1f%%->%.1f%%\n', ...
        Kp_crit, Kp_pid, Ki_pid, Kd_pid, i_pid_t.Overshoot, i_pid_t.SettlingTime, i_wu_b.Overshoot, i_aw_b.Overshoot);
end
