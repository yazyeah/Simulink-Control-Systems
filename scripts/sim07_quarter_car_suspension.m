function metrics = sim07_quarter_car_suspension(paths, C)
% SIM07_QUARTER_CAR_SUSPENSION  Chapter 8.1 — Case Study I (Second-Order System)
% Quarter-Car Passive Suspension Vibration System:
%   ms = 250 kg, ks = 16000 N/m (wn = 8 rad/s = 1.273 Hz), cs = 2*zeta*ms*wn
% Covers:
%   1. Exact analytical vs Simulink verification of standard 2nd-order step response
%      across zeta in {0.2, 0.4, 0.707, 1.0, 1.5}
%   2. Realistic half-sine speed bump road excitation (h = 0.10 m, T_b = 0.5 s)
%      evaluating body displacement z(t), acceleration z''(t) (RMS ride comfort),
%      and suspension travel z(t) - zr(t)
%   3. Extension (Appendix B): Frequency-domain transmissibility (sqrt(2) invariant point)
%      and phase portraits (z, z').

    fprintf('\n=== [Ch.8.1] Running Case Study I: 2nd-Order Quarter-Car Suspension ===\n');
    metrics = struct();

    ms = 250;          % Sprung mass (kg)
    ks = 16000;        % Spring stiffness (N/m)
    wn = sqrt(ks/ms);  % 8.0 rad/s (1.273 Hz)
    zetas = [0.20, 0.40, 0.7071, 1.00, 1.50];

    assignin('base', 'ms_cs1', ms);
    assignin('base', 'ks_cs1', ks);
    assignin('base', 'cs_cs1', 2 * 0.40 * ms * wn);

    %% 1. Build Physical Simulink Model (Dual-Input: Force/Step & Road Profile zr, zrdot)
    mdl = 'mdl_cs1_suspension';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); load_system(mdl);
    set_param(mdl, 'ScreenColor', 'white', 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10');

    assignin('base', 'use_bump_cs1', 0); % 0 = unit step on spring base (zr=1, zrdot=0), 1 = road bump
    assignin('base', 'bump_h', 0.10);
    assignin('base', 'bump_T', 0.50);

    % Build clean differential-equation model with offset Sums for zero feedback crossings:
    % m*z'' = ks*(zr - z) + cs*(zrdot - z')
    add_block('simulink/Sources/From Workspace',  [mdl '/Road zr'],      'Position', [20 45 105 75],    'VariableName', 'zr_in',    'NamePlacement', 'alternate');
    add_block('simulink/Sources/From Workspace',  [mdl '/Road zrdot'],   'Position', [20 135 105 165],  'VariableName', 'zrdot_in', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',     [mdl '/Deflection'],   'Position', [185 50 207 72],   'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Sum',     [mdl '/RelVel'],       'Position', [140 140 162 162], 'IconShape', 'round', 'Inputs', '|+-');
    add_block('simulink/Math Operations/Gain',    [mdl '/Spring ks'],    'Position', [245 42 305 78],   'Gain', 'ks_cs1', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Gain',    [mdl '/Damper cs'],    'Position', [245 132 305 168], 'Gain', 'cs_cs1', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Sum',     [mdl '/ForceSum'],     'Position', [350 82 375 128],  'IconShape', 'rectangular', 'Inputs', '++');
    add_block('simulink/Math Operations/Gain',    [mdl '/Inv Mass 1_m'], 'Position', [415 87 485 123],  'Gain', '1/ms_cs1', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',   [mdl '/Vel Int'],      'Position', [525 90 560 120],  'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',   [mdl '/Pos Int'],      'Position', [620 90 655 120],  'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/Scope',             [mdl '/Scope'],        'Position', [730 15 765 45]);
    add_block('simulink/Sinks/To Workspace',      [mdl '/z_out'],        'Position', [720 90 780 118],  'VariableName', 'z',    'SaveFormat', 'Array');
    add_block('simulink/Sinks/To Workspace',      [mdl '/zdot_out'],     'Position', [585 15 645 43],   'VariableName', 'zdot', 'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/To Workspace',      [mdl '/zdd_out'],      'Position', [495 15 555 43],   'VariableName', 'zdd',  'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',           [mdl '/Clock'],        'Position', [525 275 555 305]);
    add_block('simulink/Sinks/To Workspace',      [mdl '/t_out'],        'Position', [720 276 780 304], 'VariableName', 't',    'SaveFormat', 'Array');

    add_line(mdl, 'Road zr/1',      'Deflection/1',  'autorouting', 'smart');
    add_line(mdl, 'Road zrdot/1',   'RelVel/1',      'autorouting', 'smart');
    add_line(mdl, 'Deflection/1',   'Spring ks/1',   'autorouting', 'smart');
    add_line(mdl, 'RelVel/1',       'Damper cs/1',   'autorouting', 'smart');
    add_line(mdl, 'Spring ks/1',    'ForceSum/1',    'autorouting', 'smart');
    add_line(mdl, 'Damper cs/1',    'ForceSum/2',    'autorouting', 'smart');
    add_line(mdl, 'ForceSum/1',     'Inv Mass 1_m/1','autorouting', 'smart');
    hAcc = add_line(mdl, 'Inv Mass 1_m/1', 'Vel Int/1', 'autorouting', 'smart'); set_param(hAcc, 'Name', 'z''''');
    add_line(mdl, 'Inv Mass 1_m/1', 'zdd_out/1',     'autorouting', 'smart');
    hVel = add_line(mdl, 'Vel Int/1', 'Pos Int/1',   'autorouting', 'smart'); set_param(hVel, 'Name', 'z''');
    add_line(mdl, 'Vel Int/1',      'zdot_out/1',    'autorouting', 'smart');
    add_feedback_line(mdl, 'Vel Int/1', 'RelVel/2',  215, 22, 0);
    hPos = add_line(mdl, 'Pos Int/1', 'z_out/1',     'autorouting', 'smart'); set_param(hPos, 'Name', 'z');
    add_line(mdl, 'Pos Int/1',      'Scope/1',       'autorouting', 'smart');
    add_feedback_line(mdl, 'Pos Int/1', 'Deflection/2', 248, 22, 0);
    add_line(mdl, 'Clock/1',        't_out/1',       'autorouting', 'smart');

    save_system(mdl, fullfile(paths.models, [mdl '.slx']));
    export_slx_diagram(mdl, fullfile(paths.diagrams, 'diag_cs1_suspension.png'));

    %% 2. Experiment A: Standard 2nd-Order Unit Step Verification (zrdot = 0, zr = 1)
    t_step_vec = linspace(0, 3.0, 1501)';
    assignin('base', 'zr_in',    [t_step_vec, ones(size(t_step_vec))]);
    assignin('base', 'zrdot_in', [t_step_vec, zeros(size(t_step_vec))]);

    res_step = cell(numel(zetas), 1);
    max_analytic_err = zeros(1, numel(zetas));
    os_step = zeros(1, numel(zetas));
    ts_step = zeros(1, numel(zetas));
    tr_step = zeros(1, numel(zetas));

    for k = 1:numel(zetas)
        z_cur = zetas(k);
        assignin('base', 'cs_cs1', 2 * z_cur * ms * wn);
        oo = sim(mdl, 'StartTime', '0', 'StopTime', '3.0', 'MaxStep', '0.002');
        tk = get_sig(oo, 't'); zk = get_sig(oo, 'z'); vk = get_sig(oo, 'zdot');

        % Exact closed-form analytical solution for G(s) = wn^2 / (s^2 + 2*zeta*wn*s + wn^2)
        if z_cur < 1 - 1e-6
            wd = wn * sqrt(1 - z_cur^2);
            phi = atan2(sqrt(1 - z_cur^2), z_cur);
            za = 1 - (exp(-z_cur*wn*tk) / sqrt(1 - z_cur^2)) .* sin(wd*tk + phi);
        elseif abs(z_cur - 1) <= 1e-6
            za = 1 - exp(-wn*tk) .* (1 + wn*tk);
        else
            s1 = wn * (-z_cur + sqrt(z_cur^2 - 1));
            s2 = wn * (-z_cur - sqrt(z_cur^2 - 1));
            za = 1 + (s2*exp(s1*tk) - s1*exp(s2*tk)) / (s1 - s2);
        end
        err_k = abs(zk - za);
        max_analytic_err(k) = max(err_k);
        infk = stepinfo(zk, tk, 1.0);
        os_step(k) = infk.Overshoot;
        ts_step(k) = infk.SettlingTime;
        tr_step(k) = infk.RiseTime;
        res_step{k} = struct('t', tk, 'z', zk, 'v', vk, 'za', za, 'err', err_k);
    end

    %% 3. Experiment B: Half-Sine Speed Bump Road Excitation (h = 0.10 m, T = 0.5 s)
    t_b = linspace(0, 3.0, 3001)';
    t0_b = 0.2; Tb = 0.5; hb = 0.10;
    zr_b    = zeros(size(t_b));
    zrdot_b = zeros(size(t_b));
    in_b = (t_b >= t0_b) & (t_b <= t0_b + Tb);
    zr_b(in_b)    = hb * sin(pi * (t_b(in_b) - t0_b) / Tb);
    zrdot_b(in_b) = hb * (pi / Tb) * cos(pi * (t_b(in_b) - t0_b) / Tb);

    assignin('base', 'zr_in',    [t_b, zr_b]);
    assignin('base', 'zrdot_in', [t_b, zrdot_b]);

    res_bump = cell(numel(zetas), 1);
    bump_zpeak = zeros(1, numel(zetas));
    bump_arms  = zeros(1, numel(zetas));
    bump_apeak = zeros(1, numel(zetas));
    for k = 1:numel(zetas)
        assignin('base', 'cs_cs1', 2 * zetas(k) * ms * wn);
        oo = sim(mdl, 'StartTime', '0', 'StopTime', '3.0', 'MaxStep', '0.001');
        tk = get_sig(oo, 't'); zk = get_sig(oo, 'z'); vk = get_sig(oo, 'zdot'); ak = get_sig(oo, 'zdd');
        bump_zpeak(k) = max(zk);
        bump_apeak(k) = max(abs(ak));
        bump_arms(k)  = sqrt(trapz(tk, ak.^2) / (tk(end) - tk(1)));
        res_bump{k}   = struct('t', tk, 'z', zk, 'v', vk, 'a', ak);
    end

    % Restore nominal comfort sedan zeta = 0.40 & save
    assignin('base', 'cs_cs1', 2 * 0.40 * ms * wn);
    save_system(mdl, fullfile(paths.models, [mdl '.slx']));
    close_system(mdl, 0);

    %% 4. Main-Body Plots (2 Clean Figures)
    cols5 = {C.crimson, C.navy, C.teal, C.green, C.purple};
    z_lbls = {'\zeta = 0.20 (Underdamped)', '\zeta = 0.40 (Comfort)', '\zeta = 0.707 (Optimal)', '\zeta = 1.00 (Critical)', '\zeta = 1.50 (Overdamped)'};

    % Figure 1: Step Response Across Damping Regimes + Analytical Verification Error
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 3.3], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [0 3 3 0], [0.98 0.98 1.02 1.02], C.fill_blue, 'EdgeColor', 'none', 'FaceAlpha', 0.4, 'DisplayName', '\pm2% Band');
    for k = 1:numel(zetas)
        plot(ax1, res_step{k}.t, res_step{k}.z, 'Color', cols5{k}, 'LineWidth', 1.5, 'DisplayName', z_lbls{k});
    end
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Normalized Body Response z(t)');
    xlim(ax1, [0 3.0]); ylim(ax1, [-0.05 1.62]);
    title(ax1, '(a) 2nd-Order Step Response Across Damping Ratios', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.2);

    ax2 = nexttile; hold(ax2, 'on');
    for k = 1:numel(zetas)
        semilogy(ax2, res_step{k}.t, max(res_step{k}.err, 1e-14), 'Color', cols5{k}, 'LineWidth', 1.3, 'DisplayName', sprintf('\\zeta = %.2g (max %.1e)', zetas(k), max_analytic_err(k)));
    end
    set(ax2, 'YScale', 'log');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, '|z_{Simulink}(t) - z_{exact}(t)|');
    xlim(ax2, [0 3.0]); ylim(ax2, [1e-14 1e-11]);
    title(ax2, '(b) Simulink vs. Closed-Form Analytical Error', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.2);
    save_pub_fig(fig1, fullfile(paths.plots, 'fig_cs1_step_verification.png'));

    % Figure 2: Speed Bump Road Excitation (Displacement & Vertical Acceleration)
    fig2 = figure('Units', 'inches', 'Position', [1 1 7.2 3.3], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    area(ax1, t_b, zr_b*100, 'FaceColor', C.fill_gray, 'EdgeColor', C.slate, 'LineStyle', ':', 'LineWidth', 1.2, 'FaceAlpha', 0.65, 'DisplayName', 'Road Bump z_r(t)');
    for k = [1 2 3 4]
        plot(ax1, res_bump{k}.t, res_bump{k}.z*100, 'Color', cols5{k}, 'LineWidth', 1.55, 'DisplayName', z_lbls{k});
    end
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Vertical Displacement (cm)');
    xlim(ax1, [0 2.5]); ylim(ax1, [-7.5 16.5]);
    title(ax1, '(a) Sprung-Mass Response to 10 cm Speed Bump', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.2);

    ax2 = nexttile; hold(ax2, 'on');
    for k = [1 2 3 4]
        plot(ax2, res_bump{k}.t, res_bump{k}.a, 'Color', cols5{k}, 'LineWidth', 1.5, 'DisplayName', sprintf('\\zeta=%.2g (RMS %.2f m/s^2)', zetas(k), bump_arms(k)));
    end
    yline(ax2, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Body Vertical Acceleration (m/s^2)');
    xlim(ax2, [0 2.5]);
    title(ax2, '(b) Ride Comfort: Vertical Body Acceleration', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.2);
    save_pub_fig(fig2, fullfile(paths.plots, 'fig_cs1_road_bump.png'));

    % Figure 3 (Extra Main-Body Figure): Suspension Travel (Rattle Space) & Force Breakdown
    fig3 = figure('Units', 'inches', 'Position', [1 1 7.2 3.2], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    for k = [1 2 3 4]
        zr_k = interp1(t_b, zr_b, res_bump{k}.t, 'linear', 0);
        defl_cm = (res_bump{k}.z - zr_k) * 100;
        plot(ax1, res_bump{k}.t, defl_cm, 'Color', cols5{k}, 'LineWidth', 1.5, 'DisplayName', z_lbls{k});
    end
    yline(ax1, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Suspension Travel z - z_r (cm)');
    xlim(ax1, [0 2.5]);
    title(ax1, '(a) Suspension Deflection (Rattle-Space Trade-Off)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.3);

    ax2 = nexttile; hold(ax2, 'on');
    % Force breakdown for Comfort Sedan (zeta = 0.40, k = 2)
    rb2 = res_bump{2};
    zr2 = interp1(t_b, zr_b, rb2.t, 'linear', 0);
    zrd2 = interp1(t_b, zrdot_b, rb2.t, 'linear', 0);
    F_spring = ks * (zr2 - rb2.z) / 1e3;
    F_damper = (2*0.40*ms*wn) * (zrd2 - rb2.v) / 1e3;
    F_total  = F_spring + F_damper;
    plot(ax2, rb2.t, F_spring, '-',  'Color', C.navy,    'LineWidth', 1.5, 'DisplayName', 'Spring Force F_k (kN)');
    plot(ax2, rb2.t, F_damper, '--', 'Color', C.crimson, 'LineWidth', 1.5, 'DisplayName', 'Damper Force F_c (kN)');
    plot(ax2, rb2.t, F_total,  '-',  'Color', C.teal,    'LineWidth', 1.7, 'DisplayName', 'Net Force F_k + F_c (kN)');
    yline(ax2, 0, ':', 'Color', C.slate, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Transmitted Force (kN)');
    xlim(ax2, [0 2.2]);
    title(ax2, '(b) Spring vs. Damper Force Breakdown (\zeta = 0.40)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.5);
    save_pub_fig(fig3, fullfile(paths.plots, 'fig_cs1_forces_travel.png'));

    %% 5. Appendix B Extended Figure: Frequency Transmissibility & Phase Portraits
    r_freq = logspace(-1, 1, 500); % w / wn
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 3.3], 'Visible', 'off');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [sqrt(2) 10 10 sqrt(2)], [0 0 3.2 3.2], C.fill_teal, 'EdgeColor', 'none', 'FaceAlpha', 0.30, 'DisplayName', 'Isolation Region (\omega/\omega_n > \surd2)');
    for k = 1:numel(zetas)
        z_cur = zetas(k);
        TR = sqrt((1 + (2*z_cur*r_freq).^2) ./ ((1 - r_freq.^2).^2 + (2*z_cur*r_freq).^2));
        semilogx(ax1, r_freq, TR, 'Color', cols5{k}, 'LineWidth', 1.5, 'DisplayName', sprintf('\\zeta = %.3g', z_cur));
    end
    plot(ax1, sqrt(2), 1, 'ko', 'MarkerFaceColor', C.black, 'MarkerSize', 5, 'DisplayName', 'Invariant Point (\surd2, 1)');
    set(ax1, 'XScale', 'log');
    xlabel(ax1, 'Normalized Frequency \omega / \omega_n'); ylabel(ax1, 'Displacement Transmissibility |Z / Z_r|');
    xlim(ax1, [0.1 10]); ylim(ax1, [0 3.0]);
    title(ax1, '(a) Base-Excitation Frequency Transmissibility', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.2);

    ax2 = nexttile; hold(ax2, 'on');
    for k = [1 2 3 4 5]
        plot(ax2, res_step{k}.z, res_step{k}.v, 'Color', cols5{k}, 'LineWidth', 1.5, 'DisplayName', sprintf('\\zeta = %.3g', zetas(k)));
    end
    plot(ax2, 0, 0, 'go', 'MarkerFaceColor', C.green, 'MarkerSize', 6, 'DisplayName', 'Initial State (0, 0)');
    plot(ax2, 1, 0, 'ks', 'MarkerFaceColor', C.black, 'MarkerSize', 6, 'DisplayName', 'Equilibrium (1, 0)');
    xlabel(ax2, 'Displacement z (m)'); ylabel(ax2, 'Velocity dz/dt (m/s)');
    title(ax2, '(b) Phase-Plane Trajectories of Step Response', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.3);
    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_cs1_transmissibility_phase.png'));

    %% Save Verified Metrics
    metrics.wn_rad_s         = wn;
    metrics.fn_hz            = wn / (2*pi);
    metrics.zetas            = zetas;
    metrics.step_os_pct      = os_step;
    metrics.step_ts_s        = ts_step;
    metrics.step_tr_s        = tr_step;
    metrics.analytic_max_err = max_analytic_err;
    metrics.bump_zpeak_cm    = bump_zpeak * 100;
    metrics.bump_apeak_ms2   = bump_apeak;
    metrics.bump_arms_ms2    = bump_arms;
    fprintf('  [Ch.8.1] Done! wn=%.2f rad/s | max analytic err=%.2e | Bump RMS accel=[%s] m/s^2\n', ...
        wn, max(max_analytic_err), num2str(round(bump_arms, 3)));
end
