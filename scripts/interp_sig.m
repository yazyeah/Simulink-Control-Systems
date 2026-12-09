function yq = interp_sig(t_src, y_src, t_dst)
% INTERP_SIG Safely interpolate a variable-step Simulink signal onto t_dst,
% deduplicating any repeated timestamps at discontinuities.
    [tu, idx] = unique(t_src(:), 'last');
    yq = interp1(tu, y_src(idx), t_dst(:), 'pchip');
end
