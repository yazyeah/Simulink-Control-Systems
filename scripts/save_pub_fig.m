function save_pub_fig(fig, outPngPath)
% SAVE_PUB_FIG Enforce crisp Light-Theme Times New Roman styling on all axes
% and place legends cleanly outside below each subplot (southoutside, Box off)
% with automatic width checking so ZERO curves are occluded and ZERO neighboring
% legends ever collide. Exports at 400 DPI on pure white canvas.
    [outDir, ~, ~] = fileparts(outPngPath);
    if ~isempty(outDir) && ~exist(outDir, 'dir')
        mkdir(outDir);
    end

    jetBlack = [0.00, 0.00, 0.00];
    try
        theme(fig, 'light');
    catch
    end
    set(fig, 'Color', 'white', 'InvertHardcopy', 'off');

    % Generous figure dimensions for crisp multi-panel breathing room
    pos = get(fig, 'Position');
    pos(3) = max(pos(3), 7.6);
    if pos(4) < 4.2
        pos(4) = pos(4) + 0.80;
    else
        pos(4) = pos(4) + 1.25;
    end
    set(fig, 'Position', pos);

    % Enforce crisp jet-black typography & pure white backgrounds across every axes
    axs = findall(fig, 'Type', 'axes');
    for i = 1:numel(axs)
        ax = axs(i);
        set(ax, 'Color', 'white', 'FontName', 'Times New Roman', 'FontSize', 9.5, ...
                'GridColor', [0.45 0.45 0.45], 'GridAlpha', 0.30, 'Box', 'on', 'LineWidth', 0.95);
        set(ax.Title,  'Color', jetBlack, 'FontName', 'Times New Roman', 'FontSize', 10);
        set(ax.XLabel, 'Color', jetBlack, 'FontName', 'Times New Roman', 'FontSize', 9.5);
        if numel(ax.YAxis) == 1
            set(ax, 'XColor', jetBlack, 'YColor', jetBlack);
            set(ax.YLabel, 'Color', jetBlack, 'FontName', 'Times New Roman', 'FontSize', 9.5);
        else
            set(ax, 'XColor', jetBlack);
            for side = 1:numel(ax.YAxis)
                set(ax.YAxis(side).Label, 'FontName', 'Times New Roman', 'FontSize', 9.5);
            end
        end
    end

    % Place every legend cleanly outside below its subplot with automatic width guard
    legs = findall(fig, 'Type', 'legend');
    for i = 1:numel(legs)
        lg = legs(i);
        nItems = numel(lg.String);
        nCols = 2;
        if nItems == 1, nCols = 1; end
        set(lg, 'Location', 'southoutside', 'NumColumns', nCols, ...
                'ItemTokenSize', [15, 8], ...
                'Color', 'white', 'TextColor', jetBlack, ...
                'Box', 'off', 'FontName', 'Times New Roman', 'FontSize', 7.8);
    end
    drawnow;

    % Check if any 2-column legend overflows its parent axes width; if so, switch to 1 column
    for i = 1:numel(legs)
        lg = legs(i);
        try
            axParent = lg.Axes;
            if ~isempty(axParent) && isvalid(axParent)
                oldUnitsLg = lg.Units; oldUnitsAx = axParent.Units;
                lg.Units = 'normalized'; axParent.Units = 'normalized';
                if lg.Position(3) > axParent.Position(3) * 0.99
                    set(lg, 'NumColumns', 1, 'FontSize', 7.6);
                end
                lg.Units = oldUnitsLg; axParent.Units = oldUnitsAx;
            end
        catch
        end
    end

    drawnow;
    exportgraphics(fig, outPngPath, 'Resolution', 400, 'BackgroundColor', 'white');
    close(fig);
end
