function zipPath = validate_review02()
% Review 02 - clean, temporary ERT code-generation smoke test (V3).
% Run with MiniRover MATLAB Project open. Does not edit RoverCommon.sldd.
proj = currentProject;
root = char(proj.RootFolder);
dictionaryPath = fullfile(root,'RoverCommon.sldd');
assert(isfile(dictionaryPath),'Dictionary missing: %s',dictionaryPath);
oldFolder = pwd;
oldPath = path;
oldConfig = Simulink.fileGenControl('getConfig');
restoreEnvironment = onCleanup(@() restoreSettings(oldConfig,oldFolder,oldPath)); %#ok<NASGU>
cd(root);
addpath(root,'-begin');
assert(strcmp(which('RoverCommon.sldd'),dictionaryPath), ...
    'Dictionary path conflict: %s',which('RoverCommon.sldd'));
dd = Simulink.data.dictionary.open(dictionaryPath);
assert(~dd.HasUnsavedChanges,'Save or discard pending dictionary changes first.');
sec = getSection(dd,'Design Data');
entries = find(sec);
counts = zeros(1,5);
busNames = {};
constantNames = {};
expectedHeaders = {};
for i = 1:numel(entries)
    obj = getValue(entries(i));
    name = entries(i).Name;
    if isa(obj,'Simulink.data.dictionary.EnumTypeDefinition')
        k = 1;
    elseif isa(obj,'Simulink.AliasType')
        k = 2;
    elseif isa(obj,'Simulink.Parameter')
        k = 3;
        constantNames{end+1} = name; %#ok<AGROW>
    elseif isa(obj,'Simulink.Bus')
        k = 4;
        busNames{end+1} = name; %#ok<AGROW>
    else
        k = 5;
    end
    counts(k) = counts(k)+1;
    if any(k == [1 2 4])
        expectedHeaders{end+1} = [name '.h']; %#ok<AGROW>
    end
end
assert(isequal(counts,[14 9 44 40 0]),'Unexpected inventory: %s',mat2str(counts));
fprintf('T01 PASS: 14 enums, 9 aliases, 44 constants, 40 buses = 107 entries.\n');
for i = 1:numel(busNames)
    s = Simulink.Bus.createMATLABStruct(busNames{i},[],1,dd);
    assert(isstruct(s),'Cannot resolve bus %s',busNames{i});
end
fprintf('T02 PASS: 40/40 buses resolved.\n');
gs = Simulink.Bus.createMATLABStruct('GlobalState',[],1,dd);
rc = Simulink.Bus.createMATLABStruct('ReplicaContext',[],1,dd);
ci = Simulink.Bus.createMATLABStruct('ControlInput',[],1,dd);
pm = Simulink.Bus.createMATLABStruct('PeerMonitorInput',[],1,dd);
po = Simulink.Bus.createMATLABStruct('PeerMonitorOutput',[],1,dd);
assert(~gs.g4.sonars.front.metadata.hasSample && ~gs.g4.joystick.metadata.hasSample);
assert(~gs.h7.decision.valid && ~gs.g4.decision.valid && ~gs.h7.health.faultReport.hasReport);
assert(~gs.g4.battery.metadata.hasSample && ~rc.g4.battery.hasUpdate && ~rc.g4.battery.ageKnown);
assert(~rc.g4.sonarFront.hasUpdate && ~rc.g4.sonarFront.ageKnown);
assert(~ci.snapshotValid && ~ci.quality.battery.ageKnown && ~ci.battery.metadata.hasSample);
assert(~gs.g0.motorFeedback.safety.hasStatus && ~gs.g0.motorFeedback.safety.hasAcceptedCommand);
assert(gs.g0.motorFeedback.safety.inhibitionId == 0);
assert(~pm.heartbeatAccepted && pm.heartbeatRxTimeMs == 0 && ~po.hasHeartbeat);
assert(numel(gs.h7.tof.distanceMm)==64 && numel(gs.h7.tof.zoneStatus)==64);
p = getValue(getEntry(sec,'INHIBITION_ARM_TIMEOUT'));
assert(p.Value == 16 && strcmp(p.DataType,'InhibitionFlags'));
fprintf('T03 PASS: selected conservative initialization and new fields.\n');

workDir = tempname;
mkdir(workDir);
codegenDir = fullfile(workDir,'codegen');
cacheDir = fullfile(workDir,'cache');
Simulink.fileGenControl('set','CodeGenFolder',codegenDir,'CacheFolder',cacheDir,'createDir',true);
mdl = 'RoverTypeSmokeTestV3';
assert(~bdIsLoaded(mdl),'Close the existing V3 test model before retrying.');
new_system(mdl);
closeModel = onCleanup(@() close_system(mdl,0)); %#ok<NASGU>
% Configure ERT first, then solver, to avoid reverting to variable step.
set_param(mdl,'SystemTargetFile','ert.tlc','TargetLang','C','GenCodeOnly','on');
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','0.01','StopTime','1');
% Save the temporary model before linking the dictionary, using the proven name-based link.
save_system(mdl,fullfile(workDir,[mdl '.slx']));
set_param(mdl,'DataDictionary','RoverCommon.sldd');
assert(strcmp(get_param(mdl,'DataDictionary'),'RoverCommon.sldd'),'Model dictionary link failed.');

ports = {'GlobalState','Bus: GlobalState'; ...
    'ReplicaContext','Bus: ReplicaContext'; ...
    'ControlInput','Bus: ControlInput'; ...
    'RoundDecision','Bus: RoundDecision'; ...
    'PeerMonitorInput','Bus: PeerMonitorInput'; ...
    'PeerMonitorConfig','Bus: PeerMonitorConfig'; ...
    'PeerMonitorOutput','Bus: PeerMonitorOutput'; ...
    'ConsensusResult','Enum: ConsensusResult'; ...
    'SequenceCounter','SequenceCounter'; ...
    'LamportClock','LamportClock'; ...
    'PeerFaultDiagnosis','Enum: PeerFaultDiagnosis'};
for i = 1:size(ports,1)
    name = ports{i,1}; dt = ports{i,2}; y = 30 + 45*(i-1);
    inName = [name '_in']; outName = [name '_out'];
    add_block('simulink/Sources/In1',[mdl '/' inName], ...
        'OutDataTypeStr',dt,'Position',[30 y 170 y+25]);
    if startsWith(dt,'Bus: ')
        set_param([mdl '/' inName],'BusOutputAsStruct','on');
    end
    add_block('simulink/Sinks/Out1',[mdl '/' outName], ...
        'OutDataTypeStr',dt,'Position',[400 y 500 y+25]);
    add_line(mdl,[inName '/1'],[outName '/1']);
end
constantNames = sort(constantNames);
for i = 1:numel(constantNames)
    name = constantNames{i}; obj = getValue(getEntry(sec,name));
    y = 30 + 45*(size(ports,1)+i-1);
    cn = ['Constant_' name]; on = ['Output_' name];
    add_block('simulink/Sources/Constant',[mdl '/' cn], ...
        'Value',name,'OutDataTypeStr',obj.DataType,'Position',[30 y 170 y+25]);
    add_block('simulink/Sinks/Out1',[mdl '/' on], ...
        'OutDataTypeStr',obj.DataType,'Position',[400 y 500 y+25]);
    add_line(mdl,[cn '/1'],[on '/1']);
end
save_system(mdl);
set_param(mdl,'SimulationCommand','update');
fprintf('T04 PASS: model update.\n');
slbuild(mdl);
fprintf('T05 PASS: ERT C generation.\n');

headers = dir(fullfile(codegenDir,'**','*.h'));
missing = setdiff(expectedHeaders,{headers.name});
assert(isempty(missing),'Missing generated headers: %s',strjoin(missing,', '));
for i = 1:numel(constantNames)
    name = constantNames{i}; obj = getValue(getEntry(sec,name));
    header = obj.CoderInfo.CustomAttributes.HeaderFile;
    candidates = headers(strcmp({headers.name},header));
    present = false;
    pattern = ['(?m)^\s*#\s*define\s+' regexptranslate('escape',name) '(?=\s|\()'];
    for j = 1:numel(candidates)
        content = fileread(fullfile(candidates(j).folder,candidates(j).name));
        present = present || ~isempty(regexp(content,pattern,'once'));
    end
    assert(present,'Macro not found in %s: %s',header,name);
end
assert(~dd.HasUnsavedChanges,'Unexpected unsaved dictionary modifications.');
fprintf('T06 preliminary PASS: 63/63 application headers, 44/44 macro names.\n');
zipPath = fullfile(workDir,'RoverTypeSmokeTest_Codegen_V3.zip');
zip(zipPath,codegenDir);
fprintf('\nZIP: %s\n',zipPath);
fprintf('Independent inspection and firmware ARM build still pending.\n');
end

function restoreSettings(cfg,folder,oldPath)
Simulink.fileGenControl('setConfig','config',cfg);
cd(folder);
path(oldPath);
end
