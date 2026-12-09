function h = add_feedback_line(mdl, srcPort, dstPort, yBus, xTapOffset, xDstOffset)
% ADD_FEEDBACK_LINE Connect srcPort -> dstPort via guaranteed Simulink port names,
% then shape the wire cleanly along horizontal bus y = yBus with zero overlaps.
    if nargin < 5, xTapOffset = 22; end
    if nargin < 6, xDstOffset = 0;  end

    h = add_line(mdl, srcPort, dstPort, 'autorouting', 'smart');
    pts = get_param(h, 'Points');
    p0  = pts(1, :);
    p1  = pts(end, :);

    if xDstOffset == 0
        % Bottom/top port entry directly vertically into p1(1)
        newPts = [p0; p0(1)+xTapOffset, p0(2); p0(1)+xTapOffset, yBus; p1(1), yBus; p1];
    else
        % Side port entry (e.g. left side of Sum/Subsystem with xDstOffset < 0)
        newPts = [p0; p0(1)+xTapOffset, p0(2); p0(1)+xTapOffset, yBus; p1(1)+xDstOffset, yBus; p1(1)+xDstOffset, p1(2); p1];
    end
    set_param(h, 'Points', newPts);
end
