function v = get_sig(simOut, varName)
% GET_SIG Robustly extract a logged signal as a double column vector/matrix
% from a Simulink.SimulationOutput object (supports Array, Timeseries, Struct).
    raw = simOut.get(varName);
    if isa(raw, 'timeseries')
        v = double(raw.Data);
    elseif isstruct(raw) && isfield(raw, 'signals')
        v = double(raw.signals.values);
    else
        v = double(raw);
    end
    if isvector(v)
        v = v(:);
    end
end
