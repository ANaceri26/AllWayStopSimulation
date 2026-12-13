function record_pedestrian(install)
% Record a Full HD RoadRunner replay. Select an existing RoadRunner project.
if nargin<1, install='C:\Program Files\RoadRunner\R2026b\roadrunner'; end
root=fileparts(mfilename('fullpath'));
project=uigetdir(pwd,'Choose an existing RoadRunner project');
if ~ischar(project), return; end
out=fullfile(root,'recordings',char(datetime('now','Format','yyyyMMdd_HHmmss')));
assert(~isfolder(out),'Recording folder exists. Retry in one second.');
raw=fullfile(out,'Originals');
mkdir(raw);
rr=roadrunner(project,'InstallationFolder',install);
newScene(rr);
importScene(rr,fullfile(root,'roadrunner','pedestrian','intersection.xodr'),'OpenDRIVE');
saveScene(rr,['CrossingFilm_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.rrscene']);
crossingScene(rr,root,raw,project);
name='PedestrianCrossing';
setCameraMode(rr,"follow",FocusActorID=2,FollowHeight=6,FollowDistance=8);
stopTime=10.35;
samples=[.3 2 4 5.5 7 9.5];
simulateScenario(rr,EnableLogging=true,IsBlocking=true,Pacing=1);
exportVideo(rr,VideoFolder=raw,FileName=name,VideoResolution="FullHD");
source=waitForVideo(raw,name);
makeClip(source,out,name,stopTime,samples);
fprintf('Recording saved in %s\n',out);
end

function crossingScene(rr,root,raw,project)
% Keep the common on-road interval. No offstage teleport or parked actors.
src=fullfile(root,'roadrunner','pedestrian');
actors=readtable(fullfile(src,'actors.csv'),'TextType','string','Delimiter',',');
first=max(actors.tStart);
last=min(actors.tEnd);
assert(actors.name(2)=="Car02_SS" && abs(last-first-10.35)<1e-6);
newScenario(rr);
for i=1:height(actors)
    T=readtable(fullfile(src,actors.file(i)));
    T=T(T.time>=first & T.time<=last,:);
    T.time=round(T.time-first,4);
    assert(height(T)==208 && all(abs(diff(T.time)-.05)<1e-6) && all(abs(T.x)<100));
    path=fullfile(raw,actors.file(i));
    writetable(T,path);
    args={'Name',actors.name(i),'ID',string(i),'Color',actors.color(i)};
    if actors.kind(i)=="pedestrian"
        args=[args {'AssetPath',"Characters/Citizen_Male.rrchar"}];
    end
    importScenario(rr,path,'CSV Trajectory', ...
        csvTrajectoryImportOptions('ActorImportOptions',actorImportOptions(args{:})));
end
file=['CrossingFilm_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.rrscenario'];
saveScenario(rr,file);
fid=fopen(fullfile(project,'Scenarios',file),'rb');
assert(fid>=0,'Could not read saved recording scenario.');
cleanup=onCleanup(@() fclose(fid));
bytes=fread(fid,Inf,'*uint8')';
assert(contains(char(bytes),'Citizen_Male.rrchar'),'Ped01 is missing its pedestrian model.');
fprintf('Prepared %s with three cars and one pedestrian.\n',file);
end

function path=waitForVideo(folder,name)
% Some codecs finish writing the container after exportVideo returns.
timer=tic;
lastSize=0;
while toc(timer)<300
    listing=dir(fullfile(folder,[name '.*']));
    for i=1:numel(listing)
        [~,~,ext]=fileparts(listing(i).name);
        if ~any(strcmpi(ext,{'.avi','.mp4'})), continue; end
        path=fullfile(folder,listing(i).name);
        if listing(i).bytes>0 && listing(i).bytes==lastSize
            try
                reader=VideoReader(path);
                if reader.Duration>0, return; end
            catch
                % Retry until the video index is written.
            end
        end
        lastSize=listing(i).bytes;
    end
    pause(2);
end
error('No readable RoadRunner export for %s in %s.',name,folder);
end

function makeClip(source,out,name,stopTime,samples)
reader=VideoReader(source);
fprintf('%s original: %dx%d, %.2f s\n',name,reader.Width,reader.Height,reader.Duration);
assert(reader.Duration>=stopTime-.25,'RoadRunner stopped early for %s.',name);
assert(reader.Width==1920 && reader.Height==1080,'Unexpected export size for %s.',name);
dest=fullfile(out,[name '.mp4']);
writer=VideoWriter(dest,'MPEG-4');
writer.FrameRate=reader.FrameRate;
writer.Quality=96;
open(writer);
cleanup=onCleanup(@() close(writer));
next=1;
while hasFrame(reader) && reader.CurrentTime<stopTime
    t=reader.CurrentTime;
    frame=readFrame(reader);
    writeVideo(writer,frame);
    if next<=numel(samples) && t>=samples(next)
        imwrite(frame,fullfile(fileparts(source),sprintf('%s_%02d.png',name,next)));
        next=next+1;
    end
end
clear cleanup
check=VideoReader(dest);
assert(abs(check.Duration-stopTime)<.3 && next>numel(samples),'Incomplete clip for %s.',name);
fprintf('Saved %s (%.2f s)\n',dest,check.Duration);
end
