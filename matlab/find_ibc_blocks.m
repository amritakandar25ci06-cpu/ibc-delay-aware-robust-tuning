function find_ibc_blocks(model)
%FIND_IBC_BLOCKS  List the blocks you need to map in config_ibc.m:
%PID controllers, inductors/capacitors/resistors, step sources and
%logged signals, with the current value of each parameter.
if nargin < 1, model = 'interleavedfinal_PI'; end
load_system(model);
blks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
pat  = '^(P|I|Inductance|Capacitance|Resistance|l|c|R|L|C|Before|After|Time|VariableName|Amplitude)$';
fprintf('\n%-70s %-14s %s\n', 'Block', 'Parameter', 'Value');
for k = 1:numel(blks)
    b = blks{k};
    try dp = get_param(b, 'DialogParameters'); catch, continue; end
    if isempty(dp), continue; end
    mt = '';
    try mt = get_param(b, 'MaskType'); catch, end
    bt = get_param(b, 'BlockType');
    interesting = contains(lower([mt ' ' bt]), {'pid','rlc','induct','capac','resist', ...
        'step','towork','dc voltage','load'});
    if ~interesting, continue; end
    f = fieldnames(dp);
    for j = 1:numel(f)
        if ~isempty(regexp(f{j}, pat, 'once'))
            fprintf('%-70s %-14s %s\n', b, f{j}, get_param(b, f{j}));
        end
    end
end
fprintf('\nTo Workspace / logged signals:\n');
tw = find_system(model, 'LookUnderMasks', 'all', 'BlockType', 'ToWorkspace');
for k = 1:numel(tw)
    fprintf('  %-60s  name = %s  format = %s\n', tw{k}, ...
        get_param(tw{k}, 'VariableName'), get_param(tw{k}, 'SaveFormat'));
end
end
