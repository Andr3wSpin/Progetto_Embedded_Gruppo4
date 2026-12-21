function backupPath = apply_review03_dictionary()

% Review 03 - Peer Monitor dictionary update.

proj = currentProject;
dictionaryPath = fullfile(proj.RootFolder, ...
    'RoverCommon.sldd');

dd = Simulink.data.dictionary.open(dictionaryPath);

assert(~dd.HasUnsavedChanges, ...
    'Dictionary contains unsaved changes.');

sec = getSection(dd, 'Design Data');

% Verify Review 02 baseline.
entries = find(sec);

assert(numel(entries) == 107, ...
    'Unexpected dictionary inventory.');

assert(~any(strcmp({entries.Name}, ...
    'PeerMonitorStatus')), ...
    'PeerMonitorStatus already exists.');

entry = getEntry(sec, 'PeerMonitorOutput');
bus = getValue(entry);

expectedFields = {
    'availability', ...
    'hasHeartbeat', ...
    'lastHeartbeatTimeMs', ...
    'lastHeartbeat', ...
    'consecutiveMisses', ...
    'totalMisses', ...
    'sequenceGapCount'
};

assert(isa(bus, 'Simulink.Bus'));
assert(isequal({bus.Elements.Name}, expectedFields), ...
    'Unexpected PeerMonitorOutput definition.');

% Create backup outside repository.
backupDir = tempname;
mkdir(backupDir);

backupPath = fullfile(backupDir, ...
    'RoverCommon_before_Review03.sldd');

[ok,msg] = copyfile(dictionaryPath, backupPath);
assert(ok, 'Backup failed: %s', msg);

fprintf('Backup: %s\n', backupPath);

try

    % PM01 / PM05: local monitor diagnostic status.
    status = Simulink.data.dictionary.EnumTypeDefinition;

    % Replace the automatically created default member.
    appendEnumeral(status, 'TEMP_MEMBER', 255, '');
    removeEnumeral(status, 1);

    appendEnumeral(status, 'NOT_INITIALIZED', 0, ...
        'Monitor has not completed initialization');

    removeEnumeral(status, 1);

    appendEnumeral(status, 'OK', 1, ...
        'Local monitor context is valid');

    appendEnumeral(status, 'INVALID_CONFIG', 2, ...
        'Invalid monitor configuration');

    appendEnumeral(status, 'INVALID_TIME', 3, ...
        'Invalid local temporal context');

    status.Description = ...
        'Local diagnostic status of the Peer Monitor';

    status.StorageType = 'uint8';
    status.DefaultValue = 'NOT_INITIALIZED';
    status.DataScope = 'Exported';
    status.HeaderFile = 'PeerMonitorStatus.h';
    status.AddClassNameToEnumNames = true;

    addEntry(sec, 'PeerMonitorStatus', status);

    % Extend PeerMonitorOutput without reordering fields.
    e = Simulink.BusElement;

    e.Name = 'monitorStatus';
    e.DataType = 'Enum: PeerMonitorStatus';
    e.Dimensions = 1;
    e.Description = ...
        'Validity of the local peer monitoring context';

    bus.Elements = [reshape(bus.Elements,1,[]), e];

    setValue(entry, bus);

    % Verify inventory and bus resolution.
    entries = find(sec);

    assert(numel(entries) == 108, ...
        'Unexpected final inventory.');

    busCount = 0;

    for i = 1:numel(entries)

        v = getValue(entries(i));

        if isa(v, 'Simulink.Bus')

            s = Simulink.Bus.createMATLABStruct( ...
                entries(i).Name, [], 1, dd);

            assert(isstruct(s));

            busCount = busCount + 1;

        end
    end

    assert(busCount == 40);

    % Verify conservative default output.
    output = Simulink.Bus.createMATLABStruct( ...
        'PeerMonitorOutput', [], 1, dd);

    assert(output.monitorStatus == ...
        PeerMonitorStatus.NOT_INITIALIZED);

    assert(output.availability == ...
        PeerAvailability.UNKNOWN);

    assert(~output.hasHeartbeat);

    % Commit dictionary changes.
    saveChanges(dd);

    fprintf('PASS: PeerMonitorStatus created.\n');
    fprintf('PASS: PeerMonitorOutput updated.\n');
    fprintf('PASS: 40/40 buses resolved.\n');
    fprintf('PASS: Conservative default output.\n');
    fprintf('PASS: 108 dictionary definitions.\n');
    fprintf('Review 03 dictionary patch saved.\n');

catch ME

    if dd.HasUnsavedChanges
        discardChanges(dd);
    end

    fprintf(2, 'Patch failed. Backup: %s\n', ...
        backupPath);

    rethrow(ME);

end

end