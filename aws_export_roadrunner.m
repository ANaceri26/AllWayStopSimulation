function folder = aws_export_roadrunner(what, folder, originOffset)
%AWS_EXPORT_ROADRUNNER  Write RoadRunner replay files (road + one CSV per actor).
%   aws_export_roadrunner('queue')        simulate a scenario and export it
%   aws_export_roadrunner('all')          every scenario in aws_scenario('list')
%   aws_export_roadrunner(R, folder)      export an existing aws_simulate result
%   aws_export_roadrunner(..., folder, originOffset)
%       originOffset: metres the RoadRunner vehicle origin sits BEHIND the geometric
%       centre (0 = centre, ~1.4 = rear axle). Shifts car positions only.
%
%   Output folder (default roadrunner/<scenario>/):
%     intersection.xodr   four-way stop road (copied from roadrunner/)
%     car01.csv ...       time,x,y,z,yaw,pitch,roll  (s, m, rad)  - same layout as the AEB export
%     ped01.csv ...       pedestrians, same layout
%     actors.csv          file,name,kind,color,tStart,tEnd  (read by import_aws_roadrunner)
%     replay_info.txt     scenario summary
%
%   Every CSV covers the whole run. Before a car appears and after it leaves the map it
%   is parked off-stage (x = 1000 + 10*i, y = 1000), with 1 ms jumps so it does not
%   streak across the scene. This is recorded playback, not live co-simulation.

root = fileparts(mfilename('fullpath'));
if nargin < 1, what = 'queue'; end
if nargin < 3, originOffset = 0; end
if ischar(what) || isstring(what)
    name = char(what);
    if strcmpi(name, 'all')
        names  = aws_scenario('list');
        folder = cell(size(names));
        for k = 1:numel(names)
            folder{k} = aws_export_roadrunner(names{k}, '', originOffset);
        end
        return
    end
    [cars, peds, P] = aws_scenario(name);
    R = aws_simulate(P, cars, peds);
    R.name = name;
else
    R = what;
    name = R.name;
    if isempty(name), name = 'custom'; end
end
if nargin < 2 || isempty(folder), folder = fullfile(root, 'roadrunner', name); end
if ~exist(folder, 'dir'), mkdir(folder); end

P = R.P;
assert(P.w == 3.5 && P.b == 6 && P.L <= 52 && P.b + P.Lout <= 52, 'aws_export_roadrunner:geometry', ...
    ['intersection.xodr is built for w = 3.5, b = 6, roads up to 52 m. Edit and rerun ' ...
     'roadrunner/make_intersection_xodr.py for other geometry.']);
copyfile(fullfile(root, 'roadrunner', 'intersection.xodr'), fullfile(folder, 'intersection.xodr'));

t = R.t(:);
N = size(R.X, 2);
rows = {};                                   % file, name, kind, color, tStart, tEnd
for i = 1:N
    yaw = R.YAW(:, i);
    x = R.X(:, i) - originOffset*cos(yaw);
    y = R.Y(:, i) - originOffset*sin(yaw);
    if R.isRunner(i), kind = 'runner'; color = '#d62728'; else, kind = 'car'; color = '#2584e5'; end
    file = sprintf('car%02d.csv', i);
    [t0, t1] = writeActor(fullfile(folder, file), t, x, y, yaw, [1000 + 10*i, 1000]);
    dirs = 'SENW';
    rows(end + 1, :) = {file, sprintf('Car%02d_%s%s', i, dirs(R.cars(i).approach + 1), ...
        upper(R.cars(i).turn)), kind, color, t0, t1}; %#ok<AGROW>
end
for q = 1:numel(R.peds)
    px = R.PX(:, q);  py = R.PY(:, q);
    d  = R.peds(q).p1(:)' - R.peds(q).p0(:)';
    yaw = repmat(atan2(d(2), d(1)), numel(t), 1);
    file = sprintf('ped%02d.csv', q);
    [t0, t1] = writeActor(fullfile(folder, file), t, px, py, yaw, [1000 + 10*q, 1050]);
    rows(end + 1, :) = {file, sprintf('Ped%02d', q), 'pedestrian', '#2ca02c', t0, t1}; %#ok<AGROW>
end
actors = cell2table(rows, 'VariableNames', {'file', 'name', 'kind', 'color', 'tStart', 'tEnd'});
writetable(actors, fullfile(folder, 'actors.csv'));

f = fopen(fullfile(folder, 'replay_info.txt'), 'w');
assert(f >= 0, 'aws_export_roadrunner:write', 'Cannot write to %s', folder);
c = onCleanup(@() fclose(f));
fprintf(f, 'All-way stop - RoadRunner replay\nScenario: %s\nMATLAB: %s\n', name, version('-release'));
fprintf(f, 'Duration: %.2f s, step %.3f s\nCars: %d (runners: %d), pedestrians: %d\n', ...
    t(end), P.dt, N, sum(R.isRunner), numel(R.peds));
fprintf(f, 'Entry order: [%s]\nMinimum separation in MATLAB (car bodies %.1f x %.1f m): %.2f m\n', ...
    num2str(R.order), P.carLen, P.carWid, R.minSep);
fprintf(f, 'Collision steps: %d, false starts: %d\n', R.nCollisionSteps, R.nFalseStart);
fprintf(f, 'Positions: vehicle centre shifted back by %.2f m (originOffset). Yaw: radians, CCW from +X.\n', originOffset);
fprintf(f, 'Parked actors wait off-stage at x >= 1000 m.\n');
fprintf(f, 'Import intersection.xodr (OpenDRIVE, keep coordinates), then each CSV as CSV Trajectory.\n');
fprintf(f, 'This is prerecorded playback, not live controller execution.\n');
fprintf('RoadRunner replay files: %s\n', folder);
end

function [t0, t1] = writeActor(path, t, x, y, yaw, park)
on = ~isnan(x);
assert(any(on), 'aws_export_roadrunner:empty', 'Actor never appears: %s', path);
k1 = find(on, 1);  k2 = find(on, 1, 'last');
assert(all(on(k1:k2)), 'aws_export_roadrunner:gap', 'Actor disappears mid-run: %s', path);
T = t;  X = x;  Y = y;  A = yaw;
X(~on) = park(1);  Y(~on) = park(2);  A(~on) = 0;
% 1 ms jumps between parking spot and the road, so interpolation never draws the car
% sliding across the map.
extraT = [];  extraP = zeros(0, 3);
if k1 > 1, extraT(end + 1) = t(k1) - 1e-3;  extraP(end + 1, :) = [park 0]; end
if k2 < numel(t), extraT(end + 1) = t(k2 + 1) - 1e-3;  extraP(end + 1, :) = [x(k2) y(k2) yaw(k2)]; end
T = [T; extraT(:)];  X = [X; extraP(:, 1)];  Y = [Y; extraP(:, 2)];  A = [A; extraP(:, 3)];
[T, ord] = sort(T);  X = X(ord);  Y = Y(ord);  A = A(ord);
f = fopen(path, 'w');
assert(f >= 0, 'aws_export_roadrunner:write', 'Cannot write %s', path);
c = onCleanup(@() fclose(f));
fprintf(f, 'time,x,y,z,yaw,pitch,roll\n');
fprintf(f, '%.4f,%.6f,%.6f,0,%.6f,0,0\n', [T X Y A]');
t0 = t(k1);  t1 = t(k2);
end
