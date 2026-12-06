function [t, y] = get_signal(out, name)
%GET_SIGNAL  Read a logged signal from a SimulationOutput, whatever the
%logging format (To Workspace timeseries / struct / array, or logsout).
names = out.who;
if any(strcmp(names, name))
    v = out.get(name);
elseif any(strcmp(names, 'logsout'))
    v = out.get('logsout').getElement(name);
else
    error('Signal "%s" not found. Logged: %s', name, strjoin(names, ', '));
end
if isa(v, 'Simulink.SimulationData.Signal'), v = v.Values; end
if isa(v, 'timeseries')
    t = v.Time; y = v.Data;
elseif isstruct(v) && isfield(v, 'signals')
    t = v.time; y = v.signals.values;
elseif isnumeric(v)
    t = out.get('tout'); y = v;
else
    error('Unsupported format for signal "%s".', name);
end
t = double(t(:)); y = double(squeeze(y)); y = y(:);
end
