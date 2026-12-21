function report = compare_peer_monitor_traces(mil,sil)
% Compare the complete output buses returned by test_peer_monitor.
% Run both modes in the same project and check both oracle reports first.
assert(~isempty(mil) && isequal(size(mil),size(sil)),'Scenario count or shape differs.');
names = string({mil.scenario})';
assert(all(strlength(names)>0) && numel(unique(names))==numel(names) ...
    && isequal(names,string({sil.scenario})'),'Missing or mismatched scenario.');
dd = Simulink.data.dictionary.open(fullfile(currentProject().RootFolder,'RoverCommon.sldd'));
schema = Simulink.Bus.createMATLABStruct('PeerMonitorOutput',[],1,dd);
report = table(names,zeros(size(names)),zeros(size(names)),zeros(size(names)), ...
    'VariableNames',{'Scenario','Samples','Leaves','Values'});
for k = 1:numel(mil)
    a = mil(k).output;
    b = sil(k).output;
    assert(isstruct(a) && isfield(a,'monitorStatus') && isa(a.monitorStatus,'timeseries'), ...
        '%s: missing MIL monitorStatus.',names(k));
    samples = numel(a.monitorStatus.Time);
    assert(samples>0,'%s: empty MIL trace.',names(k));
    grid = (0:samples-1)' * 0.01;
    [leaves,values] = compareNode(a,b,schema,grid,char(names(k)));
    report{k,2:4} = [samples leaves values];
end
end

function [leaves,values] = compareNode(a,b,schema,grid,path)
if isstruct(schema)
    keys = sort(fieldnames(schema));
    assert(isstruct(a) && isscalar(a) && isstruct(b) && isscalar(b) && ...
        isequal(sort(fieldnames(a)),keys) && isequal(sort(fieldnames(b)),keys), ...
        '%s: bus fields differ from dictionary.',path);
    leaves = 0;
    values = 0;
    for k = 1:numel(keys)
        key = keys{k};
        [l,v] = compareNode(a.(key),b.(key),schema.(key),grid,[path '.' key]);
        leaves = leaves + l;
        values = values + v;
    end
else
    assert(isa(a,'timeseries') && isa(b,'timeseries'),'%s: missing timeseries.',path);
    % All current output leaves are scalar per tick. Allow 1e-8 s only on time.
    tol = 1e-8;
    assert(isequal(size(a.Time),size(b.Time)) && numel(a.Time)==numel(grid) && ...
        all(abs(a.Time(:)-grid)<=tol) && all(abs(b.Time(:)-grid)<=tol) && ...
        all(abs(a.Time(:)-b.Time(:))<=tol),'%s: time grid differs.',path);
    assert(strcmp(class(a.Data),class(schema)) && strcmp(class(b.Data),class(schema)), ...
        '%s: expected %s, MIL %s, SIL %s.',path,class(schema),class(a.Data),class(b.Data));
    assert(isequal(size(a.Data),size(b.Data)) && numel(a.Data)==numel(grid), ...
        '%s: data shape or sample count differs.',path);
    assert(isequal(a.Data,b.Data),'%s: MIL and SIL values differ.',path);
    leaves = 1;
    values = numel(a.Data);
end
end
