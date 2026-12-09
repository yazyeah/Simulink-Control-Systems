function export_slx_diagram(sysPath, outPngPath)
% EXPORT_SLX_DIAGRAM Export a Simulink model or subsystem diagram to a
% high-resolution (400 DPI), pure white-background, crisp bold black-line PNG.
%   - Pure white block interiors (no color fills) & pure black outlines/text
%   - Times New Roman 11 pt font on blocks & signal labels
%   - Hides redundant round Sum names to prevent bottom-arrow text overlap
%   - Uses open_system(..., 'force') so all R2025b SVG/mask icons render cleanly
%   - Surgically boldens straight horizontal/vertical signal wires & block borders
%     without blurring text or arrowheads.

    global SKIP_SLX_DIAGRAMS ONLY_SLX_NAMES
    if ~isempty(SKIP_SLX_DIAGRAMS) && SKIP_SLX_DIAGRAMS
        [~, outBase] = fileparts(outPngPath);
        if isempty(ONLY_SLX_NAMES) || ~any(strcmp(outBase, ONLY_SLX_NAMES))
            return;
        end
    end

    rootMdl = strtok(sysPath, '/');
    if ~bdIsLoaded(rootMdl)
        load_system(rootMdl);
    end
    set_param(rootMdl, 'ScreenColor', 'white');
    try
        set_param(rootMdl, 'PaperPositionMode',         'auto');
        set_param(rootMdl, 'DefaultBlockFontName',      'Times New Roman');
        set_param(rootMdl, 'DefaultBlockFontSize',      11);
        set_param(rootMdl, 'DefaultAnnotationFontName', 'Times New Roman');
        set_param(rootMdl, 'DefaultLineFontName',       'Times New Roman');
        set_param(rootMdl, 'DefaultLineFontSize',       10);
    catch
    end

    % Pure white blocks with crisp black borders/text; hide redundant Sum labels
    blks = find_system(sysPath, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(blks)
        b = blks{i};
        if strcmp(b, sysPath), continue; end
        btype = get_param(b, 'BlockType');
        try
            set_param(b, 'FontName', 'Times New Roman', 'FontSize', 11);
        catch
        end
        try
            if strcmp(btype, 'Mux')
                set_param(b, 'BackgroundColor', 'black');
            else
                set_param(b, 'BackgroundColor', 'white');
                set_param(b, 'ForegroundColor', 'black');
            end
            if strcmp(btype, 'Sum')
                set_param(b, 'ShowName', 'off');
            end
        catch
        end
    end

    [outDir, ~, ~] = fileparts(outPngPath);
    if ~isempty(outDir) && ~exist(outDir, 'dir')
        mkdir(outDir);
    end

    % Force-open canvas (works cleanly on masked subsystems too!) + brief pause for math font init
    open_system(sysPath, 'force');
    drawnow;
    pause(0.35);

    % Export high-DPI PNG directly from Simulink
    print(['-s' sysPath], '-dpng', '-r400', outPngPath);

    % Post-process: remove any stray print page-border hairline + bolden wires + crop
    img = imread(outPngPath);
    % Clear outer 6-pixel frame in case Simulink print draws a page-edge hairline
    img(1:6, :, :) = 255; img(end-5:end, :, :) = 255;
    img(:, 1:6, :) = 255; img(:, end-5:end, :) = 255;

    if size(img, 3) == 3
        gray = uint8(0.299*double(img(:,:,1)) + 0.587*double(img(:,:,2)) + 0.114*double(img(:,:,3)));
        nonWhite = any(img < 248, 3);
    else
        gray = img;
        nonWhite = img < 248;
    end

    % Also blank any full-height stray page-edge line within 40 px of right border
    colDarkFrac = mean(gray < 200, 1);
    strayCols = find(colDarkFrac > 0.85);
    if ~isempty(strayCols)
        img(:, strayCols, :) = 255;
        gray(:, strayCols) = 255;
        nonWhite(:, strayCols) = false;
    end

    % Detect strictly straight dark horizontal & vertical runs (wires & box borders >= 22 px)
    darkMask = (gray < 180);
    minRun = 22;
    hMask = conv2(double(darkMask), ones(1, minRun), 'same') >= (minRun - 1);
    hMask = conv2(double(hMask),    ones(1, minRun), 'same') > 0;
    hMask = hMask & darkMask;

    vMask = conv2(double(darkMask), ones(minRun, 1), 'same') >= (minRun - 1);
    vMask = conv2(double(vMask),    ones(minRun, 1), 'same') > 0;
    vMask = vMask & darkMask;

    hBold = conv2(double(hMask), [1; 1; 1], 'same') > 0;
    vBold = conv2(double(vMask), [1, 1, 1], 'same') > 0;
    wireBold = hBold | vBold;

    if size(img, 3) == 3
        for ch = 1:3
            plane = img(:,:,ch);
            plane(wireBold) = min(plane(wireBold), uint8(12));
            img(:,:,ch) = plane;
        end
    else
        img(wireBold) = min(img(wireBold), uint8(12));
    end

    [rows, cols] = find(nonWhite);
    if ~isempty(rows)
        pad = 28;
        r1 = max(1, min(rows) - 8);
        r2 = min(size(img, 1), max(rows) + 8);
        c1 = max(1, min(cols) - 8);
        c2 = min(size(img, 2), max(cols) + 8);
        cropped = img(r1:r2, c1:c2, :);
        h = size(cropped, 1);
        w = size(cropped, 2);
        canvas = uint8(255 * ones(h + 2*pad, w + 2*pad, size(img, 3)));
        canvas(pad+1:pad+h, pad+1:pad+w, :) = cropped;
        imwrite(canvas, outPngPath);
    else
        imwrite(img, outPngPath);
    end
end
