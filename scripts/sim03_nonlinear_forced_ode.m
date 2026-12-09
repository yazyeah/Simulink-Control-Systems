function metrics = sim03_nonlinear_forced_ode(paths, C)
% SIM03_NONLINEAR_FORCED_ODE  Nonlinear Forced ODE (Baseline)
% Solves x'' + sin(x')*x' + cos(x)*x = u0, x(0) = 0, x'(0) = 0, t in [0, 100] s
% Compares ode45, ode23, ode113 at default tolerance (1e-3), tight (1e-5),
% and ultra-tight reference (1e-9) for u0 = 0.9 and u0 = 2.0.

    fprintf('\n=== Running Nonlinear Forced ODE: Nonlinear Forced ODE & Solver Sensitivity ===\n');
    metrics = struct();

    mdl = 'mdl_ex2_nonlinear_ode';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); load_system(mdl);
    set_param(mdl, 'ScreenColor', 'white');

    assignin('base', 'u0_ex2', 0.9);

    add_block('simulink/Sources/Constant',                   [mdl '/Constant'],   'Position', [25 78 65 108],   'Value', 'u0_ex2');
    add_block('simulink/Math Operations/Sum',                [mdl '/Sum'],        'Position', [120 75 148 145], 'IconShape', 'rectangular', 'Inputs', '+--');
    add_block('simulink/Continuous/Integrator',              [mdl '/Integrator1'],'Position', [205 95 242 125], 'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Continuous/Integrator',              [mdl '/Integrator'], 'Position', [315 95 352 125], 'InitialCondition', '0', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Trigonometric Function',[mdl '/cos(x)'],  'Position', [430 85 478 115], 'Operator', 'cos', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Product',            [mdl '/Product'],    'Position', [535 95 572 135], 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Trigonometric Function',[mdl '/sin(xdot)'],'Position', [310 180 358 210],'Operator', 'sin', 'NamePlacement', 'alternate');
    add_block('simulink/Math Operations/Product',            [mdl '/Product1'],   'Position', [430 190 468 230], 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/Scope',                        [mdl '/Scope'],      'Position', [645 20 682 52]);
    add_block('simulink/Sinks/To Workspace',                 [mdl '/x_out'],      'Position', [495 15 555 43],  'VariableName', 'x',    'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sinks/To Workspace',                 [mdl '/xdot_out'],   'Position', [495 155 555 183], 'VariableName', 'xdot', 'SaveFormat', 'Array', 'NamePlacement', 'alternate');
    add_block('simulink/Sources/Clock',                      [mdl '/Clock'],      'Position', [520 300 552 330]);
    add_block('simulink/Sinks/To Workspace',                 [mdl '/t_out'],      'Position', [635 301 695 329],'VariableName', 't',    'SaveFormat', 'Array');

    add_line(mdl, 'Constant/1',    'Sum/1',        'autorouting', 'smart');
    h1 = add_line(mdl, 'Sum/1',    'Integrator1/1','autorouting', 'smart'); set_param(h1, 'Name', 'x''''');
    h2 = add_line(mdl, 'Integrator1/1','Integrator/1','autorouting', 'smart'); set_param(h2, 'Name', 'x''');
    h3 = add_line(mdl, 'Integrator/1', 'cos(x)/1',    'autorouting', 'smart'); set_param(h3, 'Name', 'x');
    add_line(mdl, 'cos(x)/1',      'Product/1',    'autorouting', 'smart');
    add_line(mdl, 'Integrator/1',  'Product/2',    'autorouting', 'smart');
    add_line(mdl, 'Integrator1/1', 'sin(xdot)/1',  'autorouting', 'smart');
    add_line(mdl, 'sin(xdot)/1',   'Product1/1',   'autorouting', 'smart');
    add_line(mdl, 'Integrator1/1', 'Product1/2',   'autorouting', 'smart');
    % Clean non-crossing feedback return lines (Product1 inner @ y=250, Product outer @ y=276)
    add_feedback_line(mdl, 'Product1/1', 'Sum/2', 250, 22, -22);
    add_feedback_line(mdl, 'Product/1',  'Sum/3', 276, 22, -40);
    add_line(mdl, 'Integrator/1',  'Scope/1',      'autorouting', 'smart');
    add_line(mdl, 'Integrator/1',  'x_out/1',      'autorouting', 'smart');
    add_line(mdl, 'Integrator1/1', 'xdot_out/1',   'autorouting', 'smart');
    add_line(mdl, 'Clock/1',       't_out/1',      'autorouting', 'smart');

    save_system(mdl, fullfile(paths.models, [mdl '.slx']));
    export_slx_diagram(mdl, fullfile(paths.diagrams, 'diag_ex2_nonlinear_ode.png'));

    solvers = {'ode45', 'ode23', 'ode113'};
    tols    = {'1e-3', '1e-5', '1e-9'};
    u_vals  = [0.9, 2.0];
    data    = cell(numel(u_vals), numel(tols), numel(solvers));

    for iu = 1:numel(u_vals)
        assignin('base', 'u0_ex2', u_vals(iu));
        for it = 1:numel(tols)
            relStr = tols{it};
            absStr = 'auto';
            if strcmp(relStr, '1e-9'), absStr = '1e-11'; end
            for is = 1:numel(solvers)
                oo = sim(mdl, 'StartTime', '0', 'StopTime', '100', ...
                         'Solver', solvers{is}, 'RelTol', relStr, 'AbsTol', absStr);
                t_s = get_sig(oo, 't');
                x_s = get_sig(oo, 'x');
                v_s = get_sig(oo, 'xdot');
                data{iu, it, is} = struct('t', t_s, 'x', x_s, 'xdot', v_s, 'npts', numel(t_s));
            end
        end
    end
    assignin('base', 'u0_ex2', 0.9);
    save_system(mdl, fullfile(paths.models, [mdl '.slx']));
    close_system(mdl, 0);

    % Compute quantitative errors vs ode45 RelTol=1e-9 reference on uniform grid
    t_grid = linspace(0, 100, 4001)';
    err_table = zeros(numel(u_vals), numel(tols), numel(solvers));
    npts_table = zeros(numel(u_vals), numel(tols), numel(solvers));
    x_final_table = zeros(numel(u_vals), numel(tols), numel(solvers));
    for iu = 1:numel(u_vals)
        ref = data{iu, 3, 1}; % ode45 at 1e-9
        [t_ref_u, idx_u] = unique(ref.t);
        x_ref_g = interp1(t_ref_u, ref.x(idx_u), t_grid, 'pchip');
        for it = 1:numel(tols)
            for is = 1:numel(solvers)
                d = data{iu, it, is};
                [t_u, iu_idx] = unique(d.t);
                xg = interp1(t_u, d.x(iu_idx), t_grid, 'pchip');
                err_table(iu, it, is) = max(abs(xg - x_ref_g));
                npts_table(iu, it, is) = d.npts;
                x_final_table(iu, it, is) = d.x(end);
            end
        end
    end

    %% Plot Main-Body Figure: 2x2 Solver & Tolerance Comparison
    fig1 = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    scols = {C.navy, C.crimson, C.teal};
    slst  = {'-', '--', '-.'};

    % (a) u0 = 0.9, Default RelTol = 1e-3
    ax1 = nexttile; hold(ax1, 'on');
    for is = 1:3
        d = data{1, 1, is};
        plot(ax1, d.t, d.x, slst{is}, 'Color', scols{is}, 'LineWidth', 1.45, 'DisplayName', solvers{is});
    end
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Displacement x(t)');
    xlim(ax1, [0 100]);
    title(ax1, '(a) u_0 = 0.9, Default Tolerance (RelTol = 10^{-3})', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'best', 'Box', 'on', 'FontSize', 8);

    % (b) u0 = 0.9, Tight RelTol = 1e-5 (+ 1e-9 ref)
    ax2 = nexttile; hold(ax2, 'on');
    for is = 1:3
        d = data{1, 2, is};
        plot(ax2, d.t, d.x, slst{is}, 'Color', scols{is}, 'LineWidth', 1.45, 'DisplayName', [solvers{is} ' (10^{-5})']);
    end
    dref1 = data{1, 3, 1};
    plot(ax2, dref1.t, dref1.x, ':', 'Color', C.amber, 'LineWidth', 1.2, 'DisplayName', 'ode45 ref (10^{-9})');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Displacement x(t)');
    xlim(ax2, [0 100]);
    title(ax2, '(b) u_0 = 0.9, Tight Tolerance (RelTol = 10^{-5})', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'best', 'Box', 'on', 'FontSize', 7.5);

    % (c) u0 = 2.0, Default RelTol = 1e-3
    ax3 = nexttile; hold(ax3, 'on');
    for is = 1:3
        d = data{2, 1, is};
        plot(ax3, d.t, d.x, slst{is}, 'Color', scols{is}, 'LineWidth', 1.45, 'DisplayName', solvers{is});
    end
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, 'Displacement x(t)');
    xlim(ax3, [0 100]);
    title(ax3, '(c) u_0 = 2.0, Default Tolerance (RelTol = 10^{-3})', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'best', 'Box', 'on', 'FontSize', 8);

    % (d) u0 = 2.0, Tight RelTol = 1e-5 (+ 1e-9 ref)
    ax4 = nexttile; hold(ax4, 'on');
    for is = 1:3
        d = data{2, 2, is};
        plot(ax4, d.t, d.x, slst{is}, 'Color', scols{is}, 'LineWidth', 1.45, 'DisplayName', [solvers{is} ' (10^{-5})']);
    end
    dref2 = data{2, 3, 1};
    plot(ax4, dref2.t, dref2.x, ':', 'Color', C.amber, 'LineWidth', 1.2, 'DisplayName', 'ode45 ref (10^{-9})');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, 'Displacement x(t)');
    xlim(ax4, [0 100]);
    title(ax4, '(d) u_0 = 2.0, Tight Tolerance (RelTol = 10^{-5})', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'best', 'Box', 'on', 'FontSize', 7.5);

    save_pub_fig(fig1, fullfile(paths.plots, 'fig_ex2_solver_comparison.png'));

    %% Extra Main-Body Figure: Nonlinear Damping Sign-Switching & Restoring Force Mechanism
    figM = figure('Units', 'inches', 'Position', [1 1 7.2 5.2], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile; hold(ax1, 'on');
    fill(ax1, [0 100 100 0], [-1.1 -1.1 0 0], C.fill_red, 'EdgeColor', 'none', 'FaceAlpha', 0.30, 'DisplayName', 'Negative Damping (sin(x'') < 0)');
    plot(ax1, dref1.t, sin(dref1.xdot), '-', 'Color', C.navy, 'LineWidth', 1.3, 'DisplayName', 'sin(x''(t)), u_0 = 0.9');
    yline(ax1, 0, '--', 'Color', C.crimson, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xlabel(ax1, 'Time t (s)'); ylabel(ax1, 'Damping Factor sin(x'')');
    xlim(ax1, [0 100]); ylim(ax1, [-1.1 1.1]);
    title(ax1, '(a) Nonlinear Damping Sign-Switching (u_0 = 0.9)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax2 = nexttile; hold(ax2, 'on');
    fill(ax2, [0 100 100 0], [-1.1 -1.1 0 0], C.fill_red, 'EdgeColor', 'none', 'FaceAlpha', 0.30, 'DisplayName', 'Negative Damping (sin(x'') < 0)');
    plot(ax2, dref2.t, sin(dref2.xdot), '-', 'Color', C.crimson, 'LineWidth', 1.2, 'DisplayName', 'sin(x''(t)), u_0 = 2.0');
    yline(ax2, 0, '--', 'Color', C.black, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    xlabel(ax2, 'Time t (s)'); ylabel(ax2, 'Damping Factor sin(x'')');
    xlim(ax2, [0 100]); ylim(ax2, [-1.1 1.1]);
    title(ax2, '(b) Nonlinear Damping Sign-Switching (u_0 = 2.0)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 7.5);

    ax3 = nexttile; hold(ax3, 'on');
    xg_pot = linspace(-2, 10, 800);
    f_rest = xg_pot .* cos(xg_pot);
    plot(ax3, xg_pot, f_rest, '-', 'Color', C.navy, 'LineWidth', 1.7, 'DisplayName', 'Restoring Force x cos(x)');
    yline(ax3, 0.9, '--', 'Color', C.teal,    'LineWidth', 1.3, 'DisplayName', 'Forcing u_0 = 0.9');
    yline(ax3, 2.0, '-.', 'Color', C.crimson, 'LineWidth', 1.3, 'DisplayName', 'Forcing u_0 = 2.0');
    yline(ax3, 0,   ':',  'Color', C.slate,   'LineWidth', 0.8, 'HandleVisibility', 'off');
    xlabel(ax3, 'Displacement x'); ylabel(ax3, 'Force x cos(x)');
    xlim(ax3, [-2 10]); ylim(ax3, [-8 10]);
    title(ax3, '(c) Multi-Well Restoring Force vs. Forcing Levels', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.5);

    ax4 = nexttile; hold(ax4, 'on');
    plot(ax4, dref1.t, dref1.xdot, '-',  'Color', C.navy,    'LineWidth', 1.4, 'DisplayName', 'Velocity x''(t), u_0 = 0.9');
    plot(ax4, dref2.t, dref2.xdot, '--', 'Color', C.crimson, 'LineWidth', 1.2, 'DisplayName', 'Velocity x''(t), u_0 = 2.0');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, 'Velocity dx/dt');
    xlim(ax4, [0 100]);
    title(ax4, '(d) Reference State Velocity Comparison (10^{-9})', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'best', 'Box', 'on', 'FontSize', 7.8);
    save_pub_fig(figM, fullfile(paths.plots, 'fig_ex2_mechanism.png'));

    %% Plot Appendix B Extended Figure: Phase Portraits & Logarithmic Error Evolution
    figB = figure('Units', 'inches', 'Position', [1 1 7.2 5.4], 'Visible', 'off');
    tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % (a) Phase portrait u0 = 0.9
    ax1 = nexttile; hold(ax1, 'on');
    plot(ax1, dref1.x, dref1.xdot, '-', 'Color', C.navy, 'LineWidth', 1.2, 'DisplayName', 'ode45 (10^{-9})');
    plot(ax1, dref1.x(1), dref1.xdot(1), 'o', 'Color', C.green, 'MarkerFaceColor', C.green, 'MarkerSize', 6, 'DisplayName', 'Start (0, 0)');
    plot(ax1, dref1.x(end), dref1.xdot(end), 's', 'Color', C.crimson, 'MarkerFaceColor', C.crimson, 'MarkerSize', 6, 'DisplayName', 'End (t = 100 s)');
    xlabel(ax1, 'State x(t)'); ylabel(ax1, 'Velocity dx/dt');
    title(ax1, '(a) Phase Portrait (u_0 = 0.9)', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'best', 'Box', 'on', 'FontSize', 8);

    % (b) Phase portrait u0 = 2.0
    ax2 = nexttile; hold(ax2, 'on');
    plot(ax2, dref2.x, dref2.xdot, '-', 'Color', C.crimson, 'LineWidth', 1.1, 'DisplayName', 'ode45 (10^{-9})');
    plot(ax2, dref2.x(1), dref2.xdot(1), 'o', 'Color', C.green, 'MarkerFaceColor', C.green, 'MarkerSize', 6, 'DisplayName', 'Start (0, 0)');
    plot(ax2, dref2.x(end), dref2.xdot(end), 's', 'Color', C.navy, 'MarkerFaceColor', C.navy, 'MarkerSize', 6, 'DisplayName', 'End (t = 100 s)');
    xlabel(ax2, 'State x(t)'); ylabel(ax2, 'Velocity dx/dt');
    title(ax2, '(b) Phase Portrait (u_0 = 2.0)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'best', 'Box', 'on', 'FontSize', 8);

    % (c) Log error evolution for u0 = 0.9
    ax3 = nexttile; hold(ax3, 'on');
    [t_u1, i_u1] = unique(dref1.t); x_r1 = interp1(t_u1, dref1.x(i_u1), t_grid, 'pchip');
    lbls_e = {'ode45 (10^{-3})', 'ode23 (10^{-3})', 'ode113 (10^{-3})', 'ode45 (10^{-5})', 'ode23 (10^{-5})', 'ode113 (10^{-5})'};
    it_idx = [1 1 1 2 2 2]; is_idx = [1 2 3 1 2 3];
    ecols  = {C.navy, C.crimson, C.teal, C.navy, C.crimson, C.teal};
    elst   = {'-', '-', '-', '--', '--', '--'};
    for k = 1:6
        d = data{1, it_idx(k), is_idx(k)};
        [tu, iu_] = unique(d.t);
        xg = interp1(tu, d.x(iu_), t_grid, 'pchip');
        semilogy(ax3, t_grid, max(abs(xg - x_r1), 1e-12), elst{k}, 'Color', ecols{k}, 'LineWidth', 1.2, 'DisplayName', lbls_e{k});
    end
    set(ax3, 'YScale', 'log');
    xlabel(ax3, 'Time t (s)'); ylabel(ax3, '|x(t) - x_{ref}(t)|');
    xlim(ax3, [0 100]); ylim(ax3, [1e-8 1e2]);
    title(ax3, '(c) Trajectory Divergence vs. Reference (u_0 = 0.9)', 'FontWeight', 'bold');
    legend(ax3, 'Location', 'southeast', 'NumColumns', 2, 'Box', 'on', 'FontSize', 7);

    % (d) Log error evolution for u0 = 2.0
    ax4 = nexttile; hold(ax4, 'on');
    [t_u2, i_u2] = unique(dref2.t); x_r2 = interp1(t_u2, dref2.x(i_u2), t_grid, 'pchip');
    for k = 1:6
        d = data{2, it_idx(k), is_idx(k)};
        [tu, iu_] = unique(d.t);
        xg = interp1(tu, d.x(iu_), t_grid, 'pchip');
        semilogy(ax4, t_grid, max(abs(xg - x_r2), 1e-12), elst{k}, 'Color', ecols{k}, 'LineWidth', 1.2, 'DisplayName', lbls_e{k});
    end
    set(ax4, 'YScale', 'log');
    xlabel(ax4, 'Time t (s)'); ylabel(ax4, '|x(t) - x_{ref}(t)|');
    xlim(ax4, [0 100]); ylim(ax4, [1e-8 1e2]);
    title(ax4, '(d) Trajectory Divergence vs. Reference (u_0 = 2.0)', 'FontWeight', 'bold');
    legend(ax4, 'Location', 'southeast', 'NumColumns', 2, 'Box', 'on', 'FontSize', 7);

    save_pub_fig(figB, fullfile(paths.plots, 'fig_appB_ex2_phase_error.png'));

    %% Save Verified Metrics
    metrics.max_err_u09_tol1e3 = squeeze(err_table(1, 1, :)).';
    metrics.max_err_u09_tol1e5 = squeeze(err_table(1, 2, :)).';
    metrics.max_err_u09_tol1e9 = squeeze(err_table(1, 3, :)).';
    metrics.max_err_u20_tol1e3 = squeeze(err_table(2, 1, :)).';
    metrics.max_err_u20_tol1e5 = squeeze(err_table(2, 2, :)).';
    metrics.max_err_u20_tol1e9 = squeeze(err_table(2, 3, :)).';
    metrics.npts_u09_tol1e3    = squeeze(npts_table(1, 1, :)).';
    metrics.npts_u09_tol1e5    = squeeze(npts_table(1, 2, :)).';
    metrics.npts_u20_tol1e3    = squeeze(npts_table(2, 1, :)).';
    metrics.npts_u20_tol1e5    = squeeze(npts_table(2, 2, :)).';
    metrics.xfinal_u09_tol1e3  = squeeze(x_final_table(1, 1, :)).';
    metrics.xfinal_u09_tol1e5  = squeeze(x_final_table(1, 2, :)).';
    metrics.xfinal_u20_tol1e3  = squeeze(x_final_table(2, 1, :)).';
    metrics.xfinal_u20_tol1e5  = squeeze(x_final_table(2, 2, :)).';
    metrics.u09_range          = [min(dref1.x), max(dref1.x)];
    metrics.u20_range          = [min(dref2.x), max(dref2.x)];
    fprintf('  Done! u0=0.9 err(1e-3)=[%.2e,%.2e,%.2e] err(1e-5)=[%.2e,%.2e,%.2e]\n', ...
        metrics.max_err_u09_tol1e3, metrics.max_err_u09_tol1e5);
    fprintf('         u0=2.0 err(1e-3)=[%.2e,%.2e,%.2e] err(1e-5)=[%.2e,%.2e,%.2e]\n', ...
        metrics.max_err_u20_tol1e3, metrics.max_err_u20_tol1e5);
end
