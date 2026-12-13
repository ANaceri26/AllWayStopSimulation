function rr = import_aws_roadrunner(projectFolder, installationFolder, name, originOffset, projectPath)
%IMPORT_AWS_ROADRUNNER  Build a RoadRunner scene + scenario for one all-way-stop run.
%   rr = import_aws_roadrunner(uigetdir(pwd, 'Select RoadRunner project'), 'C:\Program Files\RoadRunner\R2026b\roadrunner', 'queue')
%   Requires RoadRunner + RoadRunner Scenario; the MATLAB API needs Automated Driving Toolbox.
%   projectFolder must be an existing RoadRunner project (create it in RoadRunner first).
%   Pass an open roadrunner object as projectFolder to reuse a running session.

if nargin < 2, installationFolder = ''; end
if nargin < 3, name = 'queue'; end
if nargin < 4, originOffset = 0; end
if nargin < 5
    projectPath = '';
    if ~isa(projectFolder, 'roadrunner'), projectPath = projectFolder; end
end
assert(exist('roadrunner', 'file') ~= 0, 'import_aws_roadrunner:api', ...
    'RoadRunner MATLAB API not found. Use the manual import in README.md.');
folder = aws_export_roadrunner(name, '', originOffset);

if isa(projectFolder, 'roadrunner')
    rr = projectFolder;
else
    assert(exist(projectFolder, 'dir') == 7, 'import_aws_roadrunner:project', ...
        'Create a RoadRunner project first, then pass its folder.');
    if isempty(installationFolder)
        rr = roadrunner(projectFolder);
    else
        rr = roadrunner(projectFolder, 'InstallationFolder', installationFolder);
    end
end

stamp = datestr(now, 'yyyymmdd_HHMMSS'); %#ok<TNOW1,DATST>
newScene(rr);
importScene(rr, fullfile(folder, 'intersection.xodr'), 'OpenDRIVE');
saveScene(rr, ['AWS_' name '_' stamp '.rrscene']);
newScenario(rr);

actors = readtable(fullfile(folder, 'actors.csv'), 'TextType', 'string', 'Delimiter', ',');
for k = 1:height(actors)
    a = actorImportOptions('Name', actors.name(k), 'Color', actors.color(k));
    if actors.kind(k) == "pedestrian"
        % R2026b can silently substitute Sedan when it cannot resolve the path.
        a = actorImportOptions('Name', actors.name(k), 'Color', actors.color(k), ...
            'AssetPath', "Characters/Citizen_Male.rrchar");
    end
    importScenario(rr, fullfile(folder, actors.file(k)), 'CSV Trajectory', ...
        csvTrajectoryImportOptions('ActorImportOptions', a));
end
scenario = ['AWS_' char(name) '_' stamp '.rrscenario'];
saveScenario(rr, scenario);
if any(actors.kind == "pedestrian")
    % In the installed R2026b format the asset reference is stored in plain text.
    if ~isempty(projectPath)
        saved = fullfile(projectPath, 'Scenarios', scenario);
        fid = fopen(saved, 'rb');
        assert(fid >= 0, 'import_aws_roadrunner:read', 'Cannot inspect %s.', saved);
        cleanup = onCleanup(@() fclose(fid));
        bytes = fread(fid, Inf, '*uint8')';
        if startsWith(char(bytes), 'FileVersion: 4')
            assert(contains(char(bytes), 'Citizen_Male.rrchar'), ...
                'import_aws_roadrunner:pedAsset', ...
                'Missing pedestrian in %s. Set Ped01 Asset to Characters/Citizen_Male and save.', scenario);
        end
    end
    fprintf('Check Ped01 in Scenario Editing. Asset should be Characters/Citizen_Male.\n');
end
fprintf('Imported %d actors for "%s". Press Play in RoadRunner Scenario.\n', height(actors), name);
end
