function outs = run_sims(in, cfg)
%RUN_SIMS  Run an array of SimulationInput objects. Returns a cell array;
%an element is [] when that simulation failed.
n = numel(in);
outs = cell(n,1);
% Simulation Data Inspector keeps every run in memory and on disk; over
% thousands of simulations this fills the RAM. Switch it off and clear it.
persistent nCall
if isempty(nCall)
    nCall = 0;
    try Simulink.sdi.setAutoArchiveMode(false); Simulink.sdi.setArchiveRunLimit(0); catch, end
end
nCall = nCall + 1;
if mod(nCall, 10) == 0
    try Simulink.sdi.clear; catch, end
end
fr = 'off'; if cfg.useFastRestart, fr = 'on'; end
if cfg.useParallel && n > 1
    o = parsim(in, 'ShowProgress','off', 'TransferBaseWorkspaceVariables','on', ...
        'UseFastRestart', fr, 'StopOnError','off');
    for k = 1:n
        if isempty(o(k).ErrorMessage), outs{k} = o(k); end
    end
else
    for k = 1:n
        try
            o = sim(in(k));
            if isempty(o.ErrorMessage), outs{k} = o; end
        catch
            outs{k} = [];
        end
    end
end
end
