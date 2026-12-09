function C = setup_plot_style()
% SETUP_PLOT_STYLE Configure publication-grade Times New Roman Light-Theme
% plotting style and return a curated academic color palette.

    % Explicitly enforce Light Theme in MATLAB R2025b+ (overrides desktop dark theme!)
    try
        set(groot, 'DefaultFigureTheme', 'light');
    catch
    end

    darkInk = [0.08, 0.08, 0.08];
    set(groot, 'DefaultFigureColor',            'white');
    set(groot, 'DefaultAxesColor',              'white');
    set(groot, 'DefaultAxesXColor',             darkInk);
    set(groot, 'DefaultAxesYColor',             darkInk);
    set(groot, 'DefaultAxesZColor',             darkInk);
    set(groot, 'DefaultTextColor',              darkInk);
    set(groot, 'DefaultAxesGridColor',          [0.50, 0.50, 0.50]);
    set(groot, 'DefaultAxesMinorGridColor',     [0.72, 0.72, 0.72]);
    set(groot, 'DefaultLegendColor',            'white');
    set(groot, 'DefaultLegendTextColor',        darkInk);
    set(groot, 'DefaultLegendEdgeColor',        [0.25, 0.25, 0.25]);
    set(groot, 'DefaultAxesFontName',           'Times New Roman');
    set(groot, 'DefaultTextFontName',           'Times New Roman');
    set(groot, 'DefaultLegendFontName',         'Times New Roman');
    set(groot, 'DefaultAxesFontSize',           10);
    set(groot, 'DefaultTextFontSize',           10);
    set(groot, 'DefaultLegendFontSize',         9);
    set(groot, 'DefaultAxesLineWidth',          0.95);
    set(groot, 'DefaultLineLineWidth',          1.6);
    set(groot, 'DefaultAxesBox',                'on');
    set(groot, 'DefaultAxesXGrid',              'on');
    set(groot, 'DefaultAxesYGrid',              'on');
    set(groot, 'DefaultAxesGridLineStyle',      '--');
    set(groot, 'DefaultAxesGridAlpha',          0.32);
    set(groot, 'DefaultAxesTickDir',            'in');
    set(groot, 'DefaultTextInterpreter',        'tex');
    set(groot, 'DefaultLegendInterpreter',      'tex');
    set(groot, 'DefaultAxesTickLabelInterpreter','tex');

    % Publication colorblind-friendly academic palette
    C.navy      = [0.05, 0.24, 0.52];  % Primary curve
    C.crimson   = [0.78, 0.12, 0.16];  % Secondary / nonlinear / comparison
    C.teal      = [0.02, 0.50, 0.48];  % Tertiary curve
    C.amber     = [0.86, 0.46, 0.04];  % Highlight / 4th curve
    C.purple    = [0.46, 0.20, 0.60];  % 5th curve
    C.slate     = [0.32, 0.36, 0.42];  % Reference / dashed baseline
    C.black     = [0.08, 0.08, 0.08];  % Analytical / exact reference
    C.green     = [0.12, 0.52, 0.22];  % Stable / improved curve

    % Subtle functional fill tints (used with FaceAlpha on white canvas)
    C.fill_blue  = [0.78, 0.87, 0.96];
    C.fill_red   = [0.97, 0.82, 0.82];
    C.fill_amber = [0.98, 0.91, 0.78];
    C.fill_teal  = [0.80, 0.94, 0.92];
    C.fill_gray  = [0.86, 0.88, 0.91];
end
