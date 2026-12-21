function backupPath = apply_review02(dictionaryPath)
% Apply the Mini Rover Review 02 patch to the existing 105-entry dictionary.
% Run from the MATLAB project, with no unsaved dictionary/model changes.
% A backup is placed outside the repository. No model or generated code is edited.
if nargin == 0
    proj = currentProject;
    dictionaryPath = fullfile(proj.RootFolder, 'RoverCommon.sldd');
end
assert(isfile(dictionaryPath), 'RoverCommon.sldd not found: %s', dictionaryPath);
dd = Simulink.data.dictionary.open(dictionaryPath);
assert(~dd.HasUnsavedChanges, 'Dictionary has unsaved changes. Resolve them before patching.');
sec = getSection(dd, 'Design Data');
[counts, ~] = inventory(sec);
assert(isequal(counts, [14 9 43 39 0]), ...
    'Unexpected baseline: expected 14 enums, 9 aliases, 43 parameters, 39 buses, 0 other. Found %s.', mat2str(counts));

% Check the exact affected field names against the V2 baseline.
checks = {
    'G4Partition', {'sonars','joystick','temperature','orientation','decision','health','mode'};
    'G4ReplicaContext', {'source','sonarFront','sonarLeft','sonarRight','joystick','temperature','heading','pitch','roll','decision','health','faultReport','mode'};
    'ControlInput', {'snapshotTimeMs','snapshotValid','localMode','joystick','sonars','tof','orientationSource','orientation','temperature','encoders','motorFeedback','quality'};
    'ControlInputQuality', {'sonarFront','sonarLeft','sonarRight','tof','joystick','heading','pitch','roll','temperature','encoderLeft','encoderRight','motorSpeedLeft','motorSpeedRight','motorFeedback','actuationSafety'};
    'ActuationSafetyStatus', {'statusTimeMs','hasStatus','state','inhibitionFlags','hasAcceptedCommand','lastAcceptedCommandAgeMs','commandTimeoutCount'};
    'PeerMonitorInput', {'nowMs','heartbeatAccepted','heartbeat','sequenceGap'}
};
for i = 1:size(checks,1)
    b = getValue(getEntry(sec, checks{i,1}));
    assert(isa(b,'Simulink.Bus') && isequal({b.Elements.Name}, checks{i,2}), ...
        'Unexpected fields in %s. Patch aborted.', checks{i,1});
end
allEntries = find(sec);
allNames = {allEntries.Name};
assert(~any(ismember({'BatteryVoltageSample','INHIBITION_ARM_TIMEOUT'}, allNames)), ...
    'New entries already exist. Patch aborted.');
oldFlag = getValue(getEntry(sec,'INHIBITION_LOCAL_UNSAFE'));
assert(isa(oldFlag,'Simulink.Parameter') && oldFlag.Value == 8 && ...
    strcmp(oldFlag.DataType,'InhibitionFlags') && ...
    strcmp(oldFlag.CoderInfo.CustomStorageClass,'Define'), 'Unexpected flag configuration.');

backupDir = tempname;
mkdir(backupDir);
backupPath = fullfile(backupDir,'RoverCommon_before_Review02.sldd');
[ok,msg] = copyfile(dictionaryPath,backupPath);
assert(ok, 'Backup failed: %s', msg);
fprintf('Backup: %s\n', backupPath);

try
    % R02.2: battery voltage from G4 ADC, not an estimated SOC.
    b = Simulink.Bus;
    b.Description = 'G4 battery terminal voltage measurement; not state of charge';
    b.DataScope = 'Exported';
    b.HeaderFile = 'BatteryVoltageSample.h';
    b.Elements = [element('metadata','Bus: SampleMetadata','', ...
        'Source-side acquisition metadata'), ...
        element('voltageMv','uint16','mV','Battery terminal voltage in millivolts')];
    addEntry(sec,'BatteryVoltageSample',b);
    insertAfter(sec,'G4Partition','temperature',element('battery','Bus: BatteryVoltageSample','','G4 battery voltage'));
    insertAfter(sec,'G4ReplicaContext','temperature',element('battery','Bus: ReplicaTiming','','Battery replica timing'));
    insertAfter(sec,'ControlInput','temperature',element('battery','Bus: BatteryVoltageSample','','Battery voltage input'));
    insertAfter(sec,'ControlInputQuality','temperature',element('battery','Bus: InputQuality','','Battery input quality'));

    % R03.2: G0 inhibition correlation and distinct arm timeout cause.
    insertAfter(sec,'ActuationSafetyStatus','inhibitionFlags', ...
        element('inhibitionId','uint32','','G0-managed current inhibition identifier; reset/resync semantics in ICD'));
    p = Simulink.Parameter;
    p.Value = 16;
    p.DataType = 'InhibitionFlags';
    p.Description = 'Timeout waiting for first accepted command after rearm';
    p.CoderInfo.StorageClass = 'Custom';
    p.CoderInfo.CustomStorageClass = 'Define';
    p.CoderInfo.CustomAttributes.HeaderFile = 'InhibitionFlags.h';
    addEntry(sec,'INHIBITION_ARM_TIMEOUT',p);

    % R07.1: local receive timestamp distinct from execution time.
    insertAfter(sec,'PeerMonitorInput','nowMs', ...
        element('heartbeatRxTimeMs','TimestampMs','ms','Local complete-message RX time; meaningful only if heartbeatAccepted'));

    [counts,busNames] = inventory(sec);
    assert(isequal(counts,[14 9 44 40 0]), 'Unexpected final inventory: %s',mat2str(counts));
    fprintf('Inventory PASS: 14 enums, 9 aliases, 44 constants, 40 buses = 107 entries.\n');
    % Resolve all buses, including nested types, before saving.
    for i = 1:numel(busNames)
        s = Simulink.Bus.createMATLABStruct(busNames{i},[],1,dd);
        assert(isstruct(s), 'Bus resolution failed: %s',busNames{i});
    end
    fprintf('Bus resolution PASS: %d/%d.\n',numel(busNames),40);
    gs = Simulink.Bus.createMATLABStruct('GlobalState',[],1,dd);
    rc = Simulink.Bus.createMATLABStruct('ReplicaContext',[],1,dd);
    ci = Simulink.Bus.createMATLABStruct('ControlInput',[],1,dd);
    pm = Simulink.Bus.createMATLABStruct('PeerMonitorInput',[],1,dd);
    assert(~gs.g4.battery.metadata.hasSample && ~rc.g4.battery.hasUpdate && ~rc.g4.battery.ageKnown);
    assert(~ci.snapshotValid && ~ci.quality.battery.ageKnown && ~ci.battery.metadata.hasSample);
    assert(~gs.g0.motorFeedback.safety.hasStatus && ~gs.g0.motorFeedback.safety.hasAcceptedCommand);
    assert(~pm.heartbeatAccepted && pm.heartbeatRxTimeMs == 0);
    assert(gs.g0.motorFeedback.safety.inhibitionId == 0);
    fprintf('Conservative initialization of changed interfaces PASS.\n');
    saveChanges(dd);
catch ME
    % Preflight guaranteed no unrelated unsaved changes before the patch.
    if dd.HasUnsavedChanges
        discardChanges(dd);
    end
    fprintf(2,'Patch failed. Backup retained at: %s\n',backupPath);
    rethrow(ME);
end
fprintf('Review 02 patch saved. Code generation and PR validation still required.\n');
end

function e = element(name,datatype,unit,description)
e = Simulink.BusElement;
e.Name = name;
e.DataType = datatype;
e.Dimensions = 1;
e.Description = description;
if ~isempty(unit)
    e.Unit = unit;
end
end

function insertAfter(sec,busName,anchor,newElement)
entry = getEntry(sec,busName);
b = getValue(entry);
assert(isa(b,'Simulink.Bus'),'Not a bus: %s',busName);
old = b.Elements;
old = reshape(old,1,[]);
names = {old.Name};
assert(~any(strcmp(names,newElement.Name)),'Field already exists: %s.%s',busName,newElement.Name);
k = find(strcmp(names,anchor));
assert(isscalar(k),'Missing or ambiguous anchor: %s.%s',busName,anchor);
b.Elements = [old(1:k), newElement, old(k+1:end)];
setValue(entry,b);
fprintf('Updated %s.%s\n',busName,newElement.Name);
end

function [counts,busNames] = inventory(sec)
entries = find(sec);
counts = zeros(1,5);
busNames = {};
for i = 1:numel(entries)
    v = getValue(entries(i));
    if isa(v,'Simulink.data.dictionary.EnumTypeDefinition')
        k = 1;
    elseif isa(v,'Simulink.AliasType')
        k = 2;
    elseif isa(v,'Simulink.Parameter')
        k = 3;
    elseif isa(v,'Simulink.Bus')
        k = 4;
        busNames{end+1} = entries(i).Name; %#ok<AGROW>
    else
        k = 5;
    end
    counts(k) = counts(k)+1;
end
end
