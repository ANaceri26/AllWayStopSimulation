function rr = import_aws_roadrunner(projectFolder, installationFolder, name, originOffset)
%IMPORT_AWS_ROADRUNNER  Build a RoadRunner scene + scenario for one all-way-stop run.
%   rr = import_aws_roadrunner('C:\Users\uwinrover\Documents\Projects\DrivingSims3D\RoadRunner', 'C:\Program Files\RoadRunner\R2026b\roadrunner', 'queue')
%   Requires RoadRunner + RoadRunner Scenario; the MATLAB API needs Automated Driving Toolbox.
%   projectFolder must be an existing RoadRunner project (create it in RoadRunner first).
%   Pass an open roadrunner object as projectFolder to reuse a running session.

if nargin < 2, installationFolder = ''; end
if nargin < 3, name = 'queue'; end
if nargin < 4, originOffset = 0; end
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
        % The pedestrian asset property is not confirmed for R2024a; fall back to the
        % default (a car) and say so. Fix by hand: select the actor > Asset > Citizen_Male.
        try
            a = actorImportOptions('Name', actors.name(k), 'Color', actors.color(k), ...
                'AssetPath', "Assets/Characters/Citizen_Male.rrchar");
        catch err
            warning('import_aws_roadrunner:pedAsset', ...
                '%s imported with the default asset (%s). Change it to a pedestrian in RoadRunner.', ...
                actors.name(k), err.message);
        end
    end
    importScenario(rr, fullfile(folder, actors.file(k)), 'CSV Trajectory', ...
        csvTrajectoryImportOptions('ActorImportOptions', a));
end
saveScenario(rr, ['AWS_' name '_' stamp '.rrscenario']);
fprintf('Imported %d actors for "%s". Press Play in RoadRunner Scenario.\n', height(actors), name);
end
