function [commands,scanthecode,data]=Autonomy(state,LidarScan,cameraImage,data)
%[commands,scanthecode,data]=Autonomy(state,LidarScan,cameraImage,data)
%This function is where all processing related to autonomy takes place.
%Students can re-write this function to do whatever they desire to complete
%a given assignment. The function I/O is defined as follows:
%
%Inputs:
%state - a structure containing the vehicle state
%       state.time - time in seconds
%       state.Pos - NED location in meters [N,E,D]
%       state.Vel - velocity in meters/sec [N_dot,E_dot,D_dot]
%       state.rot - angular position in radians [roll, pitch, yaw]
%       state.rVel - angular velocity in rad/s [roll, pitch, yaw]
%LidarScan - is a point cloud expressed as an nx3 array. Each row is then a
%       point (x,y,z) in the sensor frame.
%cameraImage - A RGB picture as seen by the camera
%data - a structure that used to pass data from one iteration to the next.
%       The only data here is what you previously assigned. So it is empty
%       initially.
%
%Outputs:
%commands - a structure containing all commands
%commands.actuators - a 2x1 array of commands sent to the thrusters. The
%       first value is the port thruster and the 2nd the starboard thruster
%commands.projectiles - a 2x1 array of logicals. First value indicates if
%       the water cannon should be on. Second value is for the ball
%       launcher.
%scanthecode - a 3 element string indicating the observed light sequence.
%       e.g. "RGB". Only the first assigned value is accepted.
%data - a structure that used to pass data from one iteration to the next.
%       The only data here is what you previously assigned. So it is empty
%       initially.
%
% Layout of this file
%   1. Initialization  - everything that is created once lives in the
%                        "if isempty(data)" block (parameters, figures, handles)
%   2. LiDAR filtering - raw scan -> LidarFiltered (3 x n NED points), shared by
%                        classification and (later) obstacle avoidance
%   3. Classification  - Classify.m turns LidarFiltered into objects
%   4. Control         - RC (joystick) or waypoint following, chosen by data.useRC.
%                        waypointControl drives to data.goal, which tasks set.
%   5. Plotting        - updatePlots() only sets properties on existing handles
%                        (all figures, including detour and search plots)

%Default scanthecode report
scanthecode='';

%% ========================================================================
%  1. INITIALIZATION (runs once)
%  ========================================================================
if isempty(data)

    % ---- Mode ----
    data.useRC = false;          % true = joystick (RC), false = waypoint following
    data.objectCal = false;      % true = turn on prints for object data (clusters, area, height)

    % ---- Classifier memory (Classify.m fills it in on the first call) ----
    data.cls = [];

    % ---- RC control ----
    data.deadzone     = 0.08;
    data.buttonThresh = 0.5;
    data.joy = [];
    if data.useRC
        data.joy = sim3d.io.Joystick(ID=1);
    end

    % ---- Task Manager ----
    data.hasSelected = false;
    data.missionTasks = ["ReturnToHome", "StartGate", "FollowThePath", "ScanTheCode", "SpeedGate"]; % Dictates Priority. Case Sensitive! Use double quotes!
    % tasks: ["ReturnToHome", "StartGate", "FollowThePath", "ScanTheCode", "SpeedGate", "DeliveryTask", "Docking"]
    % search is not a task but a defaulting state.
    data.selectedTask = "";

    % data.missionSeachList = ones(length(data.missionTasks)); % binary array
    data.missionSeachList = ones(1, numel(data.missionTasks)); % binary array


    % ---- Goal (the ONLY input to navigation) ----
    %   Tasks (search, gates, dock, ...) write [N E yaw] here (yaw in rad, NED;
    %   NaN = no final yaw, end facing the direction of travel); [] = no goal,
    %   hold still. waypointControl drives to whatever is in data.goal.
    data.goal = [];
    % data.goal = [57 0 pi]; % uncomment to test navigation on its own (end facing East)
    data.useAvoidance = true;   % tasks may set false (e.g. docking), then back to true when done

    % ---- Task init ----
    % Search memory: run once so the grid exists for the search plot
    % (same idea as running Classify once on an empty point set below)
    data.roi = [];      % ROI_Query memory
    data.search = [];
    [~, data.search] = search(state, {}, data.search);
    % more stuff for other tasks if needed here.....
    data.StartGate = [];
    data.FollowThePath = [];
    data.ScanTheCode = [];
    data.ReturnToHome = [];
    data.SpeedGate = [];


    % ---- Navigation (waypointControl) ----
    %   Read-only for tasks: data.nav.status ("idle"/"turn"/"drive"/"avoid"/"align"/"arrived"),
    %   data.nav.arrived, data.nav.distErr, data.nav.waypoint, data.nav.target,
    %   data.nav.goalYaw, data.nav.followPath
    data.nav.status      = "idle";
    data.nav.arrived     = false;
    data.nav.waypoint    = [];      % [N E] goal requested by the task
    data.nav.target      = [];      % [N E] point actually driven to (waypoint moved out of objects)
    data.nav.targetClearance = 1.3; % m, target placed this far outside a raw hull
                                    %    (keep > Classify hullInflation, so avoidance still works)
    data.nav.goalYaw     = NaN;     % rad, final yaw (NaN = none)
    data.nav.distErr     = inf;     % m, distance to waypoint (inf = no waypoint)
    data.nav.lastYawErr  = [];
    data.nav.lastDistErr = [];
    data.nav.dt          = 0.1;     % s, assumed control period for the D terms
    data.nav.yawKP       = 5.0;
    data.nav.yawKD       = 0.8;
    data.nav.forwardKP   = 0.2;
    data.nav.forwardKD   = 0.02;
    data.nav.maxForward  = 0.75;    % forward command limit while driving
    data.nav.CEP99       = 0.4459;  % m, waypoint reached when closer than this
    data.nav.yawStd      = 0.0152;  % rad, heading "good enough" to start driving
    data.nav.repivotYaw  = deg2rad(45); % rad, stop and turn in place if heading error grows past this
    data.nav.holdRadius  = 1.5;     % m, after arriving, re-approach if pushed farther than this
    data.nav.goalTol     = 0.5;     % m, goal moves less than this = same goal (no reset)
    data.nav.realignYaw  = deg2rad(5); % rad, after arriving, re-align if yaw drifts past this
    data.nav.followPath  = zeros(0, 2);      % detour points still to visit [E N]
    data.nav.followHull  = zeros(0, 2);      % inflated hull being avoided [E N]
    data.nav.dockHull    = zeros(0, 2);      % dock zone circle [E N] (empty until frozen)
    data.nav.detour      = detourSettings(); % detour tuning (see detourSettings)
    data.avoidHulls      = {};      % hulls avoidance used last frame (detour plot)

    % ---- Plot settings ----
    %   One switch per figure. false = that figure is never created or updated
    %   (costs nothing). Figure 2 itself belongs to the simulator; plotMap only
    %   controls what we draw on it.
    data.plotPoints   = false;  % figure 1: mapped lidar points, 3D (heavy)
    data.plotMap      = true;   % figure 2: confirmed objects + waypoint marker
    data.plotClusters = false;  % figure 6: clustered points, one color per cluster (heavy)
    data.plotHulls    = false;  % figure 7: cluster hulls + track centroids
    data.plotDetour   = false;   % figure 8: boat-frame obstacle view + detour path on figure 2
    data.plotSearch   = false;   % figure 9: search grid, waypoints, lidar view
    data.plotROI      = false;   % figure 4: camera image with A0 color boxes

    data.maxClusters = 30;      % hull / centroid slots preallocated per frame
    data.maxTracks   = 30;
    data.plotEvery   = 5;       % update the plots every N-th call (raise to go faster)
    data.frame       = 0;
    plotXLim = [-30 30];        % East
    plotYLim = [-10 60];        % North

    % ---- LiDAR filtering (used by filterLidar below) ----
    data.lidar.minPointDist   = 0.05;             % m, drop returns closer than this to the sensor
    data.lidar.sensorOffset   = [0.27 0 -0.34]';  % m, sensor position in the boat FRD frame
    data.lidar.boatHalfLength = 1.0;              % m, self-return box (front-to-back half size)
    data.lidar.boatHalfWidth  = 0.6;              % m, self-return box (side-to-side half size)
    data.lidar.waterline      = -0.05;            % m (D), drop points lower than this
    data.lidar.maxRange       = inf;              % m, OPTIONAL speed-up: drop points farther
                                                  %    than this from the boat (inf = off)

    % ---- Run Classify once on an empty point set so the class table exists now ----
    [~, data.cls] = Classify(zeros(3, 0), state, data.cls);

    classes = data.cls.classes;
    data.classNames  = [string({classes.name}) "UNKNOWN"];
    data.classColors = [vertcat(classes.color); 0.5 0.5 0.5];   % UNKNOWN = grey
    nClass = numel(data.classNames);

    % ---- Figure 1: mapped lidar points (Easting, Northing, Up) ----
    if data.plotPoints
        data.fig1 = figure;
        data.plot = plot3(0, 0, 0, 'b.');
        grid on
        axis equal
        xlabel('Easting (m)')
        ylabel('Northing (m)')
        zlabel('Up (m)')
        axis([-30 30 -10 60 -5 5]);
    end

    % ---- Figure 4: camera image with A0 color boxes ----
    if data.plotROI
        data.roiPlot = initROIPlot(cameraImage);
    end

    % ---- Figure 6: clusters ----
    if data.plotClusters
        data.clusterFig = figure(6);
        data.clusterAx  = axes(data.clusterFig);
        data.clusterScatter = scatter(data.clusterAx, nan, nan, 12, 1, 'filled');
        grid(data.clusterAx, 'on');
        xlabel(data.clusterAx, 'Easting (m)');
        ylabel(data.clusterAx, 'Northing (m)');
        xlim(data.clusterAx, plotXLim);
        ylim(data.clusterAx, plotYLim);
        daspect(data.clusterAx, [1 1 1]);
        colormap(data.clusterAx, lines(data.maxClusters));      % one color per cluster slot
        clim(data.clusterAx, [0.5, data.maxClusters + 0.5]);
    end

    % ---- Figure 7: hulls (left) and centroids (right) ----
    if data.plotHulls
        data.hullFig = figure(7);
        data.tl = tiledlayout(data.hullFig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        title(data.tl, 'Cluster hulls and centroids');

        % Left tile: this frame's cluster hulls (red dotted) + remembered track hulls
        data.hullAx = nexttile(data.tl);
        hold(data.hullAx, 'on');
        grid(data.hullAx, 'on');
        daspect(data.hullAx, [1 1 1]);
        xlabel(data.hullAx, 'Easting (m)');
        ylabel(data.hullAx, 'Northing (m)');
        title(data.hullAx, 'Raw Hulls');
        xlim(data.hullAx, plotXLim);
        ylim(data.hullAx, plotYLim);

        data.hHull  = gobjects(data.maxClusters, 1);   % live cluster hulls
        for k = 1:data.maxClusters
            data.hHull(k) = patch(data.hullAx, 'Faces', zeros(0, 3), 'Vertices', zeros(0, 2), ...
                'FaceColor', 'none', 'EdgeColor', 'r', 'LineStyle', ':', 'Visible', 'off');
            data.hHull(k).UserData = 0;                % slot count last frame (first slot only)
        end
        data.hTrack = gobjects(data.maxTracks, 1);     % confirmed track hulls
        for k = 1:data.maxTracks
            data.hTrack(k) = patch(data.hullAx, 'Faces', zeros(0, 3), 'Vertices', zeros(0, 2), ...
                'FaceColor', 'none', 'EdgeColor', [0.5 0.5 0.5], 'Visible', 'off');
            data.hTrack(k).UserData = 0;
        end
        hold(data.hullAx, 'off');

        % Right tile: track centroids. filled = confirmed, hollow = unconfirmed
        data.centroidAx = nexttile(data.tl);
        hold(data.centroidAx, 'on');
        grid(data.centroidAx, 'on');
        daspect(data.centroidAx, [1 1 1]);
        xlabel(data.centroidAx, 'Easting (m)');
        ylabel(data.centroidAx, 'Northing (m)');
        title(data.centroidAx, 'Centroids');
        xlim(data.centroidAx, plotXLim);
        ylim(data.centroidAx, plotYLim);
        data.centroidConfirmed   = scatter(data.centroidAx, nan, nan, 50, [0 0 0], 'filled');
        data.centroidUnconfirmed = scatter(data.centroidAx, nan, nan, 50, [0 0 0]);
        hold(data.centroidAx, 'off');
    end

    % ---- Figure 2: the simulator's 2D map (one marker set + one hull line per class) ----
    data.fig2 = findobj('Type', 'figure', 'Number', 2);
    if isempty(data.fig2)
        data.fig2 = figure(2);          % simulator hasn't created it yet
    end
    data.ax2 = gca(data.fig2);
    hold(data.ax2, 'on');               % left on, so the simulator can't wipe our objects

    if data.plotMap
        data.fig2Hulls   = gobjects(1, nClass);
        data.fig2Markers = gobjects(1, nClass);
        for p = 1:nClass
            data.fig2Hulls(p) = plot(data.ax2, nan, nan, '-', ...
                'Color', data.classColors(p, :), 'LineWidth', 1);
            data.fig2Markers(p) = scatter(data.ax2, nan, nan, 18, 'filled', ...
                'MarkerFaceColor', data.classColors(p, :), ...
                'MarkerEdgeColor', data.classColors(p, :));
        end

        % Waypoint marker on the simulator map
        data.waypointPlot = plot(data.ax2, nan, nan, 'bo');
        data.targetPlot   = plot(data.ax2, nan, nan, 'bx', 'MarkerSize', 10, 'LineWidth', 1.5);

        % Dock zone circle (shown once the dock center is frozen)
        data.dockPlot = plot(data.ax2, nan, nan, '--', 'Color', [0.6 0.4 0.2], 'LineWidth', 1.5);
    end

    % ---- Figure 8 + detour path on figure 2 (obstacle avoidance debugging) ----
    %   Last in init: needs data.lidar, data.nav.detour and data.ax2
    if data.plotDetour
        data.detourPlot = initDetourPlots(data);
    end

    % ---- Figure 9: search grid ----
    if data.plotSearch
        data.searchPlot = initSearchPlot(data.search);
    end
    % Hide the simulator's 3D LiDAR view (drawing it is expensive)
    simLidarFig = findobj(groot, 'Type', 'figure', 'Number', 4);
    if ~isempty(simLidarFig)
        set(simLidarFig, 'Visible', 'off');
    end
end

%% ========================================================================
%  2. LIDAR FILTERING (raw scan -> NED points)
%  ========================================================================
%   LidarFiltered - 3 x n points this frame, [N; E; D] in the NED frame, with
%                   self-returns, near-sensor returns and water-line points removed.
%                   Classify uses it now; obstacle avoidance can use it later.
LidarFiltered = filterLidar(LidarScan, state, data.lidar);

%% ========================================================================
%  3. CLASSIFICATION + COLORS (filtered points -> object list | 
%  ========================================================================
%   objects  - confirmed objects (id, className, center [E N], area, height, hull, ...)
%   data.cls - classifier memory; also holds points/clusters/tracks for plotting
[objects, data.cls] = Classify(LidarFiltered, state, data.cls);
% Colors from the camera: adds objects(i).color ("red"/"green"/"unknown" for A0s)
[objects, data.roi] = ROI_Query.classifyColors(cameraImage, state, objects, data.roi);

%% ========================================================================
%  4. CONTROL
% RC check
if data.useRC
    commands = rcControl(data);
else
    % Everything to stay out of: this frame's clusters (incl. dock, unconfirmed)
    % plus confirmed objects remembered by the tracker
    hulls = data.cls.clusterHulls(data.cls.clusterAreas > 0);
    if ~isempty(objects)
        hulls = [hulls; {objects.hull}'];
    end

    %% ===================
    %  4a. TASK MANAGER
    %  ===================
    % 1) run find task for every task according to priority
    % 2) if true, "lock" or select that task. dont run find tasks anymore
    % 3) loop through selected task function/script until complete
    % 4) after completion, free up selection and repeat
    
    if (data.hasSelected == false)
        isReady = false;
        for i=1:length(data.missionSeachList)
            % for all specified missions run findTask for not completed
            if data.missionSeachList(i)
                switch data.missionTasks(i)
                    % ['ReturnToHome', 'StartGate', 'FollowThePath', 'ScanTheCode', 'SpeedGate', 'DeliveryTask', 'Docking']
                    % order does not matter here, only the order of the missionTasks array
                    case "ReturnToHome"
                        [isReady, data.ReturnToHome] = ReturnToHome.findTask(state, objects, data.ReturnToHome);
                    case "StartGate"
                        isReady = StartGate.findTask(state, objects);
                    case "FollowThePath"
                        [isReady, data.FollowThePath] = FollowThePath.findTask(state, objects, data.FollowThePath);
                    case "ScanTheCode"
                        [isReady, data.ScanTheCode] = ScanTheCode.findTask(state, objects, data.ScanTheCode);
                    case "SpeedGate"
                        [isReady, data.SpeedGate] = SpeedGate.findTask(state, objects, data.SpeedGate);
                    case "DeliveryTask"
                        % isReady = DeliveryTask.findTask( skdfsekfj );
                    case "Docking"
                        % isReady = Docking.findTask( skdfsekfj );
                    otherwise
                        fprintf("Unknown Task! what is this: %s \n", data.missionTasks(i));
                end  
                % stop the loop and select the task if ready
                if isReady
                    data.missionSeachList(i) = 0; % stop findTask for that task
                    data.selectedTask = data.missionTasks(i);
                    data.hasSelected = true;
                    break;
                end
            end
        end
        % if nothing selected, do search
        if (isReady == false)
            data.selectedTask = "no task: searching...";
        end
    end

    % Autonomy Selection
    projectileCMD = [false false];
    isComplete = false;
    switch data.selectedTask
        % tasking
        % ['ReturnToHome', 'StartGate', 'FollowThePath', 'ScanTheCode', ...
        %   ...   'SpeedGate', 'DeliveryTask', 'Docking']
        % order does not matter here, only the order of the missionTasks array
        case "ReturnToHome"
            [data.goal, isComplete, data.ReturnToHome] = ReturnToHome.autonomy(state, objects, data.nav, data.ReturnToHome);
        case "StartGate"
            [data.goal, isComplete, data.StartGate] = StartGate.autonomy(state, objects, data.StartGate);
        case "FollowThePath"
            [data.goal, isComplete, data.FollowThePath] = FollowThePath.autonomy(state, objects, data.nav, data.FollowThePath);        
        case "ScanTheCode"
            [data.goal, isComplete, scanthecode, data.ScanTheCode] = ScanTheCode.autonomy(state, objects, data.nav, cameraImage, data.ScanTheCode);
        case "SpeedGate"
            [data.goal, isComplete, data.SpeedGate] = SpeedGate.autonomy(state, objects, data.nav, data.SpeedGate);
        case "DeliveryTask"
            % [data.goal, projectileCMD, data.DeliveryTask] = DeliveryTask.autonomy( skdfsekfj );
        case "Docking"
            % [data.goal, data.Docking] = Docking.autonomy( skdfsekfj );
        otherwise
            % if nothing selected, do search
            [data.goal, data.search] = search(state, hulls, data.search);
    end
    % Keep the search coverage map current while a mission task drives
    if data.hasSelected
        [~, data.search] = search(state, hulls, data.search, "update");
    end
    % go back to finding tasks if the selectedTask returns complete
    if isComplete || (state.time > 240.0 && data.selectedTask ~= "ReturnToHome")
        data.selectedTask = "";
        data.hasSelected = false;
    end
    
    % Avoidance inputs: dock circle FIRST (so it wins over the dock's own
    % cluster hulls inside it) + its fake lidar ring as the detour trigger
    avoidHulls = data.cls.clusterHullsInflated;
    avoidLidar = LidarFiltered;
    goalHulls  = hulls;                      % RAW hulls: waypoints are moved out of these
    if ~isempty(data.cls.dock.center)
        avoidHulls = [{data.cls.dock.hull}; avoidHulls];
        avoidLidar = [LidarFiltered data.cls.dock.ring];
        goalHulls  = [{data.cls.dock.hull}; goalHulls];
    end
    data.avoidHulls = avoidHulls;            % for the detour plot (figure 8)
    data.nav.dockHull = data.cls.dock.hull;  % lets "avoid" tell when it is going around the dock

    % waypoint command
    [commands, data.nav] = waypointControl(state, data.nav, data.goal, ...
        avoidHulls, avoidLidar, data.useAvoidance, goalHulls);
    commands.projectiles = projectileCMD;
end

%% ========================================================================
%  5. PLOTTING (property updates only - nothing is created here)
%  ========================================================================
%   After control, so every figure shows this frame's goal, detour and search.
data.frame = data.frame + 1;
if mod(data.frame, data.plotEvery) == 0
    updatePlots(data, objects, state, LidarFiltered, cameraImage);
end

% drawnow limitrate;
drawnow;

%% Calibration: average area and height of clusters in view
if data.objectCal
    printObjectCalibration(data, state);
end

end
%% ========================================================================
% END MAIN LOOP


%%  LiDAR filtering: raw sensor-frame scan -> 3 x n NED points [N; E; D]
function LidarFiltered = filterLidar(LidarScan, state, f)

% Drop returns right at the sensor (compare squared distance: no sqrt needed)
d2 = sum(LidarScan .^ 2, 2);
LidarScan = LidarScan(d2 > f.minPointDist ^ 2, :);

% Sensor frame -> FRD orientation (x, -y, -z), then move origin to the boat center.
% Each column is a point.
FRDPoints = [LidarScan(:, 1)'; -LidarScan(:, 2)'; -LidarScan(:, 3)'] + f.sensorOffset;

% Drop returns that hit our own boat
onBoat = abs(FRDPoints(1, :)) < f.boatHalfLength & ...
         abs(FRDPoints(2, :)) < f.boatHalfWidth;
FRDPoints = FRDPoints(:, ~onBoat);

% FRD -> NED (yaw only)
yaw = state.rot(3);
R = [cos(yaw) -sin(yaw) 0;
     sin(yaw)  cos(yaw) 0;
     0         0        1];
LidarFiltered = R * FRDPoints + state.Pos';

% Drop points at the water line
LidarFiltered = LidarFiltered(:, LidarFiltered(3, :) < f.waterline);

% Optional range crop (off by default)
if isfinite(f.maxRange)
    dN = LidarFiltered(1, :) - state.Pos(1);
    dE = LidarFiltered(2, :) - state.Pos(2);
    LidarFiltered = LidarFiltered(:, dN .^ 2 + dE .^ 2 <= f.maxRange ^ 2);
end

end

%%  RC (joystick) control
function commands = rcControl(data)

AllSticks = axis(data.joy);
buttons   = button(data.joy);

deadzone     = data.deadzone;
buttonThresh = data.buttonThresh;

% Right stick inputs
yaw      = AllSticks(4);
throttle = -AllSticks(5);

if abs(yaw) <= deadzone
    yaw = 0;
else
    yaw = sign(yaw) * (abs(yaw) - deadzone) / (1 - deadzone);
end

if abs(throttle) <= deadzone
    throttle = 0;
else
    throttle = sign(throttle) * (abs(throttle) - deadzone) / (1 - deadzone);
end

% Differential steering
portCmd      = throttle + yaw;
starboardCmd = throttle - yaw;

% Normalize to keep outputs between -1 and 1
maxMag = max([1, abs(portCmd), abs(starboardCmd)]);
portCmd      = portCmd / maxMag;
starboardCmd = starboardCmd / maxMag;

% Deadman behavior (right bumper button)
if buttons(6) > buttonThresh 
    commands.actuators   = [0 0];
    commands.projectiles = [false false];
else
    commands.actuators   = [portCmd, starboardCmd];
    commands.projectiles = [buttons(1) > buttonThresh, buttons(2) > buttonThresh];
end

end

%% Object calibration data
function printObjectCalibration(data, state)
% Print average area and height of clusters within view radius.

if isempty(data.cls.clusterAreas)
    return
end

boatEN     = [state.Pos(2) state.Pos(1)];   % [East North]
viewRadius = 15;                            % m, what counts as "in view"

areasInView   = [];
heightsInView = [];

for k = 1:numel(data.cls.clusterAreas)
    clusterCenter = data.cls.clusterCenters(:, k)';

    if data.cls.clusterAreas(k) == 0 || any(isnan(clusterCenter))
        continue
    end

    distToBoat = norm(clusterCenter - boatEN);
    if distToBoat > viewRadius || distToBoat < 1.0
        continue
    end

    areasInView(end+1)   = data.cls.clusterAreas(k);   %#ok<AGROW>
    heightsInView(end+1) = data.cls.clusterHeights(k); %#ok<AGROW>
end

if ~isempty(areasInView)
    fprintf('In view: %d clusters | avg area %.2f m^2 | avg height %.2f m (min %.2f, max %.2f)\n', ...
        numel(areasInView), mean(areasInView), mean(heightsInView), ...
        min(heightsInView), max(heightsInView));
end
end

%%  Navigation: drive to a [N E] goal, optionally finish at a yaw. Handles ALL boat navigation.
function [commands, nav] = waypointControl(state, nav, goal, hulls, LidarFiltered, useAvoidance, goalHulls)
%[commands, nav] = waypointControl(state, nav, goal, hulls, LidarFiltered, useAvoidance, goalHulls)
%   goal          - [N E yaw] (m, m, rad NED: 0 = North, positive = clockwise),
%                   [N E] or [N E NaN] for "no final yaw" (ends facing the
%                   direction it traveled), or [] for "no goal" (thrusters off).
%   hulls         - cell array of closed, INFLATED [E N] hulls to go around
%                   (data.cls.clusterHullsInflated, + dock circle first)
%   LidarFiltered - 3 x n current-frame lidar points [N; E; D] (zone check),
%                   + the dock's fake lidar ring
%   useAvoidance  - true: detour around hulls (planDetour); false: drive straight
%   goalHulls     - cell array of closed RAW [E N] hulls (+ dock circle). A goal
%                   inside one is moved to that hull's closest edge, plus
%                   nav.targetClearance, and driven to as nav.target.
%                   nav.waypoint stays the requested goal.
%   nav  - navigation memory/settings (data.nav). Tasks may read:
%            nav.status   "idle"    no goal
%                         "turn"    turning in place toward the goal
%                         "drive"   driving to the goal (heading held)
%                         "avoid"   following detour points around a hull
%                         "align"   at the goal, turning to the final yaw
%                         "arrived" at the goal (and yaw, if given); thrusters off
%            nav.arrived    true while status is "arrived"
%            nav.distErr    m to the current target (inf when idle)
%            nav.waypoint   [N E] requested goal
%            nav.target     [N E] point actually driven to (= waypoint unless
%                           the waypoint is inside an object)
%            nav.followPath detour points still to visit [E N] (empty = none)
%
%   The goal can be changed on any call. A position move bigger than
%   nav.goalTol is a new goal (fresh D terms, detour cleared, turn first if
%   not already driving); smaller moves just update the target. A yaw change
%   on its own is picked up by "arrived" (re-aligns past nav.realignYaw).

commands.actuators = [0 0];   % safe default for every path

% ---- Goal handling ----
if isempty(goal)
    nav.status      = "idle";
    nav.arrived     = false;
    nav.waypoint    = [];
    nav.target      = [];
    nav.goalYaw     = NaN;
    nav.distErr     = inf;
    nav.lastYawErr  = [];
    nav.lastDistErr = [];
    nav = clearDetour(nav);
    return
end

goal   = goal(:)';
goalNE = goal(1:2);
nav.goalYaw = NaN;
if numel(goal) >= 3
    nav.goalYaw = goal(3);
end
hasYaw = ~isnan(nav.goalYaw);

if isempty(nav.waypoint) || norm(goalNE - nav.waypoint) > nav.goalTol
    % New goal
    nav.waypoint    = goalNE;
    nav.lastYawErr  = [];
    nav.lastDistErr = [];
    nav = clearDetour(nav);          % an old detour was planned for the old goal
    if nav.status ~= "drive"
        nav.status = "turn";
    end
else
    nav.waypoint = goalNE;   % small nudge: same goal
end

% ---- Target: the waypoint, moved out of any object it is inside ----
%   Redone every frame: hulls grow as more of an object comes into view
nav.target = placeTarget(nav.waypoint, goalHulls, nav.targetClearance);

% ---- Errors (shared by every state) ----
dN = nav.target(1) - state.Pos(1);
dE = nav.target(2) - state.Pos(2);
distErr    = hypot(dN, dE);
bearingErr = wrapToPi(state.rot(3) - atan2(dE, dN));   % >0: goal is to port, turn CCW
finalErr   = NaN;
if hasYaw
    finalErr = wrapToPi(state.rot(3) - nav.goalYaw);   % same sign convention
end
nav.distErr = distErr;
if isempty(nav.lastDistErr), nav.lastDistErr = distErr; end

% ---- Obstacle avoidance: plan / update the detour while traveling ----
if useAvoidance
    if any(nav.status == ["turn" "drive" "avoid"])
        goalEN = [nav.target(2) nav.target(1)];
        nav = planDetour(nav, state, goalEN, hulls, LidarFiltered);
        if ~isempty(nav.followPath) && nav.status ~= "avoid"
            nav.status     = "avoid";
            nav.lastYawErr = [];            % steering on a detour point now
        end
    end
else
    nav = clearDetour(nav);                 % avoidance off: drop any detour
    if nav.status == "avoid"
        nav.status     = "turn";
        nav.lastYawErr = [];
    end
end

% ---- State machine ----
%   Any switch to a state that steers on a DIFFERENT error clears lastYawErr
%   so the D term doesn't spike.
switch nav.status
    case "turn"      % turn in place until pointed at the goal
        if distErr < nav.CEP99
            nav = atGoal(nav, hasYaw);
        else
            [hc, nav] = headingPD(nav, bearingErr);
            commands.actuators = [-hc hc];
            if abs(bearingErr) < nav.yawStd
                nav.status      = "drive";
                nav.lastDistErr = distErr;   % fresh distance D term
            end
        end

    case "drive"     % drive forward while holding heading
        [hc, nav] = headingPD(nav, bearingErr);
        forwardCmd = nav.forwardKP * distErr + ...
                     nav.forwardKD * (distErr - nav.lastDistErr) / nav.dt;
        forwardCmd = max(min(forwardCmd, nav.maxForward), -nav.maxForward);

        port      = max(min(-hc + forwardCmd, 1), -1);
        starboard = max(min( hc + forwardCmd, 1), -1);
        commands.actuators = [port starboard];

        if distErr < nav.CEP99
            nav = atGoal(nav, hasYaw);
            commands.actuators = [0 0];
        elseif abs(bearingErr) > nav.repivotYaw
            % Overshot, got pushed, or goal jumped sideways: stop and turn
            nav.status = "turn";
            commands.actuators = [-hc hc];
        end

    case "avoid"     % follow detour points: keep moving while turning
        d = nav.detour;
        if distErr < nav.CEP99
            nav = atGoal(nav, hasYaw);       % reached the real goal on the way
        elseif isempty(nav.followPath)
            nav.status     = "turn";         % detour done: turn to goal, then drive
            nav.lastYawErr = [];
        else
            target    = nav.followPath(1, :);                 % [E N]
            detourErr = wrapToPi(state.rot(3) - ...
                atan2(target(1) - state.Pos(2), target(2) - state.Pos(1)));

            [hc, nav] = headingPD(nav, detourErr, d.yawKP, d.yawKD);
            
            % Throttle cap: separate one for the dock circle (big, smooth outline)
            throttleMax = d.followThrottle;
            if ~isempty(nav.dockHull) && isequal(nav.followHull, nav.dockHull)
                throttleMax = d.dockFollowThrottle;
            end
            throttle = throttleMax * max(0, cos(detourErr));
            port      = max(min(-hc + throttle, 1), -1);
            starboard = max(min( hc + throttle, 1), -1);
            commands.actuators = [port starboard];
        end

    case "align"     % at the goal: turn in place to the final yaw
        if distErr > nav.holdRadius
            nav.status = "turn";            % pushed off the point: go back
            nav.lastYawErr = [];
        elseif ~hasYaw
            nav.status = "arrived";         % final yaw was removed
        else
            [hc, nav] = headingPD(nav, finalErr);
            commands.actuators = [-hc hc];
            if abs(finalErr) < nav.yawStd
                nav.status = "arrived";
                commands.actuators = [0 0];
            end
        end

    case "arrived"   % thrusters off; react only if pushed away or rotated
        if distErr > nav.holdRadius
            nav.status = "turn";
            nav.lastYawErr = [];
        elseif hasYaw && abs(finalErr) > nav.realignYaw
            nav.status = "align";
            nav.lastYawErr = [];
        end

    otherwise        % "idle" with a goal (shouldn't happen) -> start turning
        nav.status = "turn";
end

nav.lastDistErr = distErr;
nav.arrived     = nav.status == "arrived";

end


function target = placeTarget(waypoint, hulls, clearance)
% [N E] waypoint -> [N E] target. If the waypoint is inside a hull, move it
% to the closest point on that hull's edge, then out along the edge's outward
% normal by clearance. Repeated (max 3 passes) in case that lands inside
% another hull. Not inside anything = target is the waypoint.
P = [waypoint(2) waypoint(1)];                    % [E N]

for pass = 1:3
    moved = false;
    for k = 1:numel(hulls)
        H = hulls{k};
        if size(H, 1) < 4 || ~inpolygon(P(1), P(2), H(:, 1), H(:, 2))
            continue
        end
        if any(H(1, :) ~= H(end, :))
            H(end + 1, :) = H(1, :);              % make sure it is closed
        end

        % Closest point on each edge A -> B
        A  = H(1:end-1, :);
        AB = H(2:end, :) - A;
        t  = sum((P - A) .* AB, 2) ./ max(sum(AB .^ 2, 2), eps);
        t  = min(max(t, 0), 1);
        Q  = A + t .* AB;
        [~, i] = min(sum((P - Q) .^ 2, 2));

        % Outward normal of that edge (pointing away from the hull's middle)
        n = [AB(i, 2) -AB(i, 1)] / max(norm(AB(i, :)), eps);
        if (Q(i, :) - mean(A, 1)) * n' < 0
            n = -n;
        end

        P = Q(i, :) + clearance * n;
        moved = true;
    end
    if ~moved
        break
    end
end

target = [P(2) P(1)];                             % back to [N E]
end


function nav = atGoal(nav, hasYaw)
% Reached the goal position: align to the final yaw if there is one.
if hasYaw
    nav.status = "align";
else
    nav.status = "arrived";
end
nav.lastYawErr = [];   % align steers on a different error than turn/drive
nav = clearDetour(nav);
end


function [hc, nav] = headingPD(nav, yawErr, kp, kd)
% Heading PD on yawErr (rad). Output clamped to [-1 1]; positive = turn CCW,
% applied as actuators [-hc hc]. kp/kd are optional overrides: missing or
% empty = use nav.yawKP / nav.yawKD.
if nargin < 3 || isempty(kp), kp = nav.yawKP; end
if nargin < 4 || isempty(kd), kd = nav.yawKD; end
if isempty(nav.lastYawErr)
    nav.lastYawErr = yawErr;
end
hc = kp * yawErr + kd * (yawErr - nav.lastYawErr) / nav.dt;
hc = max(min(hc, 1), -1);
nav.lastYawErr = yawErr;
end

%%  Obstacle avoidance: detour points around an inflated hull
function d = detourSettings()
% Every detour tuning number lives here (read once into data.nav.detour).

% Obstacle zone around the boat, boat frame (x forward, y right, m from center).
% A current-frame lidar point inside it is "too close".
d.zoneFront     = 3.0;    % m ahead of boat center
d.zoneBack      = 1.5;    % m behind boat center
d.zoneHalfWidth = 1.0;    % m to each side

% Following the detour
d.followReach    = 0.7;   % m, a detour point counts as reached within this
d.followThrottle = 0.2;   % max throttle while going around a hull
d.dockFollowThrottle = 0.8;  % max throttle while going around the dock zone circle

% Local heading gains for "avoid" ([] = use data.nav.yawKP / yawKD).
%   Old tuned controller: turn = kp_h * err / pi with kp_h = 7, no D term.
%   Same thing here: d.yawKP = 7 / pi; d.yawKD = 0;
d.yawKP = [];
d.yawKD = [];

end


function nav = planDetour(nav, state, goalEN, hulls, LidarFiltered)
% Keeps nav.followPath (detour points [E N]) up to date. Same order as the
% original code: PLAN first (only when not already detouring), THEN drop the
% detour points already reached. (Dropping first and replanning in the same
% frame makes the boat replan from short of the corner, over and over.)
d      = nav.detour;
boatEN = [state.Pos(2) state.Pos(1)];

% ---- 1. Not detouring: plan one if something blocks the way ----
if isempty(nav.followPath)
    [nav.followPath, nav.followHull] = newDetour(state, boatEN, goalEN, hulls, LidarFiltered, d);
end

% ---- 2. Drop detour points we've already reached ----
while ~isempty(nav.followPath) && norm(nav.followPath(1, :) - boatEN) < d.followReach
    nav.followPath(1, :) = [];
end
if isempty(nav.followPath)
    nav.followHull = zeros(0, 2);
end

end


function [path, hull] = newDetour(state, boatEN, goalEN, hulls, LidarFiltered, d)
% If a current lidar point is inside the zone, find the inflated hull holding
% that point. If the straight line to the goal crosses that hull, plan up to
% 2 corners of it:
%   SIDE - the corner farthest right or left of the boat->goal line,
%          whichever is the smaller move
%   BACK - only if the goal isn't visible from SIDE: walk the corners toward
%          the goal until it is
% A hull that contains the goal is never detoured around (the task's arrival
% distance handles a goal on/near an object). No detour = empty path and hull.
path = zeros(0, 2);
hull = zeros(0, 2);

% ---- Anything in the zone? (current scan, world -> boat frame) ----
if isempty(LidarFiltered) || norm(goalEN - boatEN) < eps
    return
end
yaw   = state.rot(3);
fwd   = [sin(yaw)  cos(yaw)];              % boat forward in [E N]
right = [cos(yaw) -sin(yaw)];              % boat right   in [E N]
rel   = [LidarFiltered(2, :)' - boatEN(1), LidarFiltered(1, :)' - boatEN(2)];   % [E N]
x = rel * fwd';
y = rel * right';
inZone = x < d.zoneFront & x > -d.zoneBack & abs(y) < d.zoneHalfWidth;
if ~any(inZone)
    return
end

% Closest in-zone point, in world [E N]
zoneIdx = find(inZone);
[~, i]  = min(x(zoneIdx) .^ 2 + y(zoneIdx) .^ 2);
hitEN   = boatEN + rel(zoneIdx(i), :);

% ---- Which inflated hull is that point inside? ----
for k = 1:numel(hulls)
    candidate = hulls{k};
    if size(candidate, 1) >= 4 && ...
            inpolygon(hitEN(1), hitEN(2), candidate(:, 1), candidate(:, 2))
        if inpolygon(goalEN(1), goalEN(2), candidate(:, 1), candidate(:, 2))
            continue                        % goal is inside: don't go around it
        end
        hull = candidate;
        break
    end
end

% ---- Only go around it if it blocks the straight line to the goal ----
if isempty(hull) || ~segmentHitsHull(boatEN, goalEN, hull)
    hull = zeros(0, 2);
    return
end

corners  = hull(1:end-1, :);               % hull is closed (last = first), drop the repeat
nCorners = size(corners, 1);

% Position of each corner relative to the boat->goal line
goalDir   = (goalEN - boatEN) / norm(goalEN - boatEN);
goalRight = [goalDir(2) -goalDir(1)];
sideways  = (corners - boatEN) * goalRight';   % + = right of the line
along     = (corners - boatEN) * goalDir';     % + = ahead, toward the goal

% SIDE point: farthest right or left, whichever is the smaller move
[rightV, rightIdx] = max(sideways);
[leftV,  leftIdx]  = min(sideways);
if abs(rightV) <= abs(leftV)
    sideIdx = rightIdx;
else
    sideIdx = leftIdx;
end
path = corners(sideIdx, :);

% BACK point: only if the goal isn't visible from the side point.
% Walk the corners toward the back until the goal is visible.
if segmentHitsHull(corners(sideIdx, :), goalEN, hull)
    nextUp   = mod(sideIdx, nCorners) + 1;       % next corner one way
    nextDown = mod(sideIdx - 2, nCorners) + 1;   % next corner the other way
    if along(nextUp) >= along(nextDown)
        direction = +1;
    else
        direction = -1;
    end

    idx = sideIdx;
    for step = 1:nCorners
        idx = mod(idx - 1 + direction, nCorners) + 1;   % next corner, wrapping
        if ~segmentHitsHull(corners(idx, :), goalEN, hull)
            break                                       % goal visible from here
        end
    end
    path(2, :) = corners(idx, :);
end

end


function nav = clearDetour(nav)
nav.followPath = zeros(0, 2);
nav.followHull = zeros(0, 2);
end


function hits = segmentHitsHull(p1, p2, hull)
% True if the straight segment p1 -> p2 passes through the INSIDE of the hull.
% Just touching the hull's edge doesn't count. Checks every 0.1 m along it.
nSamples = max(2, ceil(norm(p2 - p1) / 0.1));
samples  = p1 + linspace(0, 1, nSamples)' .* (p2 - p1);

[inside, onEdge] = inpolygon(samples(:, 1), samples(:, 2), hull(:, 1), hull(:, 2));
hits = any(inside & ~onEdge);
end

%%  Detour plots (only used when data.plotDetour is true)
function h = initDetourPlots(data)
% Figure 8: boat-frame view ("boat-up": forward points up the screen, right
% points right, so y is plotted on the horizontal axis and x on the vertical).
% Figure 2: detour path (magenta) on the simulator map.
d  = data.nav.detour;
bl = data.lidar.boatHalfLength;
bw = data.lidar.boatHalfWidth;
h.range = 10;                      % m shown around the boat

h.fig = figure(8);
h.ax  = axes(h.fig);
hold(h.ax, 'on');
grid(h.ax, 'on');
axis(h.ax, 'equal');
xlim(h.ax, [-h.range h.range]);
ylim(h.ax, [-h.range h.range]);
xlabel(h.ax, 'Right, y (m)');
ylabel(h.ax, 'Forward, x (m)');

% Things that never move: boat outline (self-return box), forward arrow, zone
plot(h.ax, [-bw bw bw -bw -bw], [bl bl -bl -bl bl], 'k-', 'LineWidth', 2);
quiver(h.ax, 0, 0, 0, bl + 0.5, 0, 'k', 'LineWidth', 2, 'MaxHeadSize', 1);
h.zone = plot(h.ax, ...
    [-d.zoneHalfWidth d.zoneHalfWidth d.zoneHalfWidth -d.zoneHalfWidth -d.zoneHalfWidth], ...
    [ d.zoneFront     d.zoneFront    -d.zoneBack     -d.zoneBack      d.zoneFront], ...
    'm--', 'LineWidth', 1.5);

% Things that change every frame start empty
h.allHulls   = plot(h.ax, nan, nan, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 1);
h.clear      = plot(h.ax, nan, nan, 'b.', 'MarkerSize', 6);
h.hit        = plot(h.ax, nan, nan, 'r.', 'MarkerSize', 12);
h.followHull = plot(h.ax, nan, nan, '-', 'Color', [1 0.5 0], 'LineWidth', 1.5);
h.path       = plot(h.ax, nan, nan, 'c.-', 'LineWidth', 2, 'MarkerSize', 10);
h.steer      = plot(h.ax, nan, nan, 'g-', 'LineWidth', 2);
hold(h.ax, 'off');

legend(h.ax, [h.allHulls h.zone h.clear h.hit h.followHull h.path h.steer], ...
    {'Inflated hulls', 'Zone', 'Lidar (clear)', 'Lidar (in zone)', ...
     'Avoided hull', 'Detour path', 'Steer direction'}, ...
    'Location', 'northeastoutside');

% Figure 2: detour path (axes already on hold from the init block)
h.mapPath = plot(data.ax2, nan, nan, 'm.-', 'LineWidth', 1.5, 'MarkerSize', 8);
end


function updateDetourPlots(h, nav, state, LidarFiltered, hulls)
% Property updates only. World [E N] -> boat frame [x y] = (world - boatEN) * toWorld'
d       = nav.detour;
boatEN  = [state.Pos(2) state.Pos(1)];
yaw     = state.rot(3);
toWorld = [sin(yaw)  cos(yaw);     % row 1: boat forward in [E N]
           cos(yaw) -sin(yaw)];    % row 2: boat right   in [E N]

% ---- Lidar: blue = clear, red = inside the zone ----
rel    = [LidarFiltered(2, :)' - boatEN(1), LidarFiltered(1, :)' - boatEN(2)];
xy     = rel * toWorld';
inZone = xy(:, 1) < d.zoneFront & xy(:, 1) > -d.zoneBack & abs(xy(:, 2)) < d.zoneHalfWidth;
set(h.clear, 'XData', xy(~inZone, 2), 'YData', xy(~inZone, 1));
set(h.hit,   'XData', xy( inZone, 2), 'YData', xy( inZone, 1));

% ---- All inflated hulls + dock circle (grey), stacked with NaN between them ----
allXY = nan(1, 2);
for k = 1:numel(hulls)
    hk = hulls{k};
    if size(hk, 1) >= 4
        allXY = [allXY; (hk - boatEN) * toWorld'; nan(1, 2)]; %#ok<AGROW>
    end
end
set(h.allHulls, 'XData', allXY(:, 2), 'YData', allXY(:, 1));

% ---- Hull being avoided (orange) and detour path from the boat (cyan) ----
if isempty(nav.followPath)
    set(h.followHull, 'XData', nan, 'YData', nan);
    set(h.path,       'XData', nan, 'YData', nan);
    set(h.mapPath,    'XData', nan, 'YData', nan);
else
    hullXY = (nav.followHull - boatEN) * toWorld';
    pathXY = [0 0; (nav.followPath - boatEN) * toWorld'];
    set(h.followHull, 'XData', hullXY(:, 2), 'YData', hullXY(:, 1));
    set(h.path,       'XData', pathXY(:, 2), 'YData', pathXY(:, 1));
    set(h.mapPath,    'XData', [boatEN(1); nav.followPath(:, 1)], ...
                      'YData', [boatEN(2); nav.followPath(:, 2)]);
end

% ---- Green line: direction to the point being steered to ----
if ~isempty(nav.followPath)
    target = nav.followPath(1, :);
elseif ~isempty(nav.target)
    target = [nav.target(2) nav.target(1)];
else
    target = [];
end
if isempty(target)
    set(h.steer, 'XData', nan, 'YData', nan);
else
    bearing = wrapToPi(atan2(target(1) - boatEN(1), target(2) - boatEN(2)) - yaw);  % + = to the right
    set(h.steer, 'XData', [0 4 * sin(bearing)], 'YData', [0 4 * cos(bearing)]);
end

% Title shows what navigation is doing
h.ax.Title.String = "nav: " + nav.status;
end

%%  Search plot (only used when data.plotSearch is true)
function h = initSearchPlot(S)
% Figure 9: seen grid (white = not seen, green = seen), search area, waypoints
% (hollow = to do, filled = done, % = patch coverage), active waypoint with its
% arrival circle, and the boat with its lidar view cone.
s = S.settings;
h.theta = linspace(0, 2*pi, 60);

h.fig = figure(9);
h.ax  = axes(h.fig);

% Seen grid as an image (rows = North, cols = East)
h.img = image(h.ax, S.cellE(1, :), S.cellN(:, 1), double(S.seen), 'CDataMapping', 'scaled');
colormap(h.ax, [1 1 1; 0.7 0.9 0.7]);   % 0 = not seen (white), 1 = seen (green)
clim(h.ax, [0 1]);
axis(h.ax, 'xy');                        % North up
h.ax.Layer = 'top';                      % grid lines drawn over the image
hold(h.ax, 'on');
grid(h.ax, 'on');
daspect(h.ax, [1 1 1]);
xlim(h.ax, s.mapEast);
ylim(h.ax, s.mapNorth);
xlabel(h.ax, 'Easting (m)');
ylabel(h.ax, 'Northing (m)');

% Search area (waypoint grid extents), never moves
plot(h.ax, s.eastRange([1 2 2 1 1]), s.northRange([1 1 2 2 1]), 'k--', 'LineWidth', 1);

% Things that change every frame start empty
h.pending = plot(h.ax, nan, nan, 'ko', 'MarkerSize', 8, 'LineWidth', 1.5);
h.done    = plot(h.ax, nan, nan, 'o', 'MarkerSize', 8, ...
                 'MarkerFaceColor', [0 0.6 0], 'MarkerEdgeColor', [0 0.6 0]);
h.current = plot(h.ax, nan, nan, 'rp', 'MarkerSize', 14, 'MarkerFaceColor', 'r');
h.arrive  = plot(h.ax, nan, nan, 'r-', 'LineWidth', 1);
h.fov     = plot(h.ax, nan, nan, 'b-', 'LineWidth', 1);
h.boat    = plot(h.ax, nan, nan, 'b.', 'MarkerSize', 20);

% Patch coverage label next to each waypoint
h.labels = gobjects(S.nWp, 1);
for k = 1:S.nWp
    h.labels(k) = text(h.ax, S.waypoints(k, 2) + 1, S.waypoints(k, 1) + 1, '0%', 'FontSize', 8);
end
hold(h.ax, 'off');

legend(h.ax, [h.pending h.done h.current h.fov], ...
    {'Waypoint (to do)', 'Waypoint (done)', 'Active waypoint', 'Lidar view'}, ...
    'Location', 'northeastoutside');
end


function updateSearchPlot(h, S, state)
% Property updates only.
s  = S.settings;
wp = S.waypoints;                        % [N E]

% Seen grid
set(h.img, 'CData', double(S.seen));

% Waypoints: to do / done
set(h.pending, 'XData', wp(~S.done, 2), 'YData', wp(~S.done, 1));
set(h.done,    'XData', wp( S.done, 2), 'YData', wp( S.done, 1));

% Active waypoint and its arrival circle
if S.current > 0
    c = wp(S.current, :);
    set(h.current, 'XData', c(2), 'YData', c(1));
    set(h.arrive,  'XData', c(2) + S.arriveRadius * cos(h.theta), ...
                   'YData', c(1) + S.arriveRadius * sin(h.theta));
else
    set(h.current, 'XData', nan, 'YData', nan);
    set(h.arrive,  'XData', nan, 'YData', nan);
end

% Boat and lidar view cone (what search marks as seen)
bN  = state.Pos(1);
bE  = state.Pos(2);
ang = state.rot(3) + linspace(-1, 1, 30) * deg2rad(s.fov) / 2;
set(h.boat, 'XData', bE, 'YData', bN);
set(h.fov,  'XData', [bE, bE + s.seenRadius * sin(ang), bE], ...
            'YData', [bN, bN + s.seenRadius * cos(ang), bN]);

% Patch coverage labels
for k = 1:S.nWp
    h.labels(k).String = sprintf('%.0f%%', 100 * S.coverage(k));
end

% Title: status, pass number, how much of the search area is seen
h.ax.Title.String = sprintf('Search: %s | pass %d | area seen %.0f%%', ...
    S.status, S.passes + 1, 100 * mean(S.seen(S.counted)));
end

%%  Plot updates - the ONE place every figure is updated (handles made in the init block)
function updatePlots(data, objects, state, LidarFiltered, cameraImage)
cls = data.cls;

% ---- Figure 1: mapped points ----
if data.plotPoints
    set(data.plot, 'XData', cls.points(2, :), ...
                   'YData', cls.points(1, :), ...
                   'ZData', -cls.points(3, :));
end

% ---- Figure 6: clustered (non-noise) points, one color per cluster ----
if data.plotClusters
    if isempty(cls.clusterLabels)
        keep = false(0, 1);
    else
        keep = cls.clusterLabels > 0;
    end

    if any(keep)
        pts = cls.points(:, keep);
        lab = mod(cls.clusterLabels(keep) - 1, data.maxClusters) + 1;   % wrap into palette
        set(data.clusterScatter, 'XData', pts(2, :)', 'YData', pts(1, :)', 'CData', lab);
    else
        set(data.clusterScatter, 'XData', nan, 'YData', nan, 'CData', 1);
    end
end

% ---- Figure 7, left: this frame's cluster hulls ----
if data.plotHulls
    valid = find(cls.clusterAreas > 0);
    setPatchPool(data.hHull, cls.clusterHulls(valid), []);

    % ---- Figure 7: tracks (left = remembered hulls, right = centroids) ----
    tracks = cls.tracks;

    if isempty(tracks)
        setPatchPool(data.hTrack, {}, []);
        set(data.centroidConfirmed,   'XData', nan, 'YData', nan, 'CData', [0 0 0]);
        set(data.centroidUnconfirmed, 'XData', nan, 'YData', nan, 'CData', [0 0 0]);
    else
        % Color of each track from the class table (grey if UNKNOWN)
        [~, row] = ismember([tracks.className], data.classNames);
        row(row == 0) = numel(data.classNames);
        colors  = data.classColors(row, :);
        centers = vertcat(tracks.center);            % [E N]
        conf    = [tracks.confirmed];

        % Confirmed track hulls
        confIdx = find(conf);
        hulls   = {tracks(confIdx).hull};
        hasHull = cellfun(@(h) size(h, 1) >= 3, hulls);
        setPatchPool(data.hTrack, hulls(hasHull), colors(confIdx(hasHull), :));

        % Centroids: filled = confirmed, hollow = unconfirmed
        setScatter(data.centroidConfirmed,   centers(conf, :),  colors(conf, :));
        setScatter(data.centroidUnconfirmed, centers(~conf, :), colors(~conf, :));
    end
end

% ---- Figure 2: confirmed objects on the simulator map ----
if data.plotMap
    if isempty(objects)
        objNames   = strings(1, 0);
        objCenters = zeros(0, 2);
    else
        objNames   = [objects.className];
        objCenters = vertcat(objects.center);
    end

    for p = 1:numel(data.classNames)
        members = find(objNames == data.classNames(p));

        if isempty(members)
            set(data.fig2Markers(p), 'XData', nan, 'YData', nan);
            set(data.fig2Hulls(p),   'XData', nan, 'YData', nan);
            continue
        end

        set(data.fig2Markers(p), 'XData', objCenters(members, 1), ...
                                 'YData', objCenters(members, 2));

        % Stack the hulls into one line with NaN between them (so each draws separately)
        hullsE = [];
        hullsN = [];
        for i = members
            h = objects(i).hull;
            if size(h, 1) >= 3
                hullsE = [hullsE; h(:, 1); NaN];
                hullsN = [hullsN; h(:, 2); NaN];
            end
        end
        if isempty(hullsE), hullsE = nan; hullsN = nan; end
        set(data.fig2Hulls(p), 'XData', hullsE, 'YData', hullsN);
    end

    % ---- Figure 2: waypoint marker (hidden when there is no goal) ----
    if isempty(data.nav.waypoint)
        set(data.waypointPlot, 'XData', nan, 'YData', nan);
    else
        set(data.waypointPlot, 'XData', data.nav.waypoint(2), 'YData', data.nav.waypoint(1));
    end

    % ---- Figure 2: target marker (x = where the boat actually drives) ----
    if isempty(data.nav.target)
        set(data.targetPlot, 'XData', nan, 'YData', nan);
    else
        set(data.targetPlot, 'XData', data.nav.target(2), 'YData', data.nav.target(1));
    end

    % ---- Figure 2: dock zone ----
    if ~isempty(data.cls.dock.center)
        a = linspace(0, 2*pi, 49);
        set(data.dockPlot, 'XData', data.cls.dock.center(1) + data.cls.dock.radius * cos(a), ...
            'YData', data.cls.dock.center(2) + data.cls.dock.radius * sin(a));
    end
end

% ---- Figure 8 + detour path on figure 2 (obstacle avoidance) ----
if data.plotDetour
    updateDetourPlots(data.detourPlot, data.nav, state, LidarFiltered, data.avoidHulls);
end

% ---- Figure 9: search grid ----
if data.plotSearch
    updateSearchPlot(data.searchPlot, data.search, state);
end

% ---- Figure 4: camera image with A0 color boxes ----
if data.plotROI
    updateROIPlot(data.roiPlot, cameraImage, data.roi, data.ScanTheCode);
end
end

%%    filling in colors
function setPatchPool(pool, hulls, colors)
% Fill a preallocated pool of patch objects with closed [E N] hulls, and hide
% the slots that were used last frame but are not needed now. The slot count
% from last frame is kept in pool(1).UserData.
n     = min(numel(hulls), numel(pool));
nPrev = pool(1).UserData;

for k = 1:n
    V = hulls{k}(1:end-1, :);                  % drop the repeated closing point
    set(pool(k), 'Vertices', V, 'Faces', 1:size(V, 1), 'Visible', 'on');
    if ~isempty(colors)
        set(pool(k), 'EdgeColor', colors(k, :));
    end
end

for k = n+1:nPrev
    set(pool(k), 'Visible', 'off');
end

pool(1).UserData = n;
end

%%    updating points
function setScatter(h, centers, colors)
% Update one scatter object; NaN keeps it hidden when there is nothing to show.
if isempty(centers)
    set(h, 'XData', nan, 'YData', nan, 'CData', [0 0 0]);
else
    set(h, 'XData', centers(:, 1), 'YData', centers(:, 2), 'CData', colors);
end
end

%%  ROI plot (only used when data.plotROI is true)
function h = initROIPlot(cameraImage)
% Figure 4: camera image with a box on every colored object in view this frame
% (A0, GateBuoy, A2). Box color = the object's current color; white = unknown yet.
% Light tower (Scan the Code): ROI searched (cyan dashed) and the detected
% panel box, drawn in the panel's color.
if isempty(cameraImage)
    cameraImage = zeros(464, 618, 3, 'uint8');   % placeholder until a frame arrives
end
h.fig = figure(3);
h.ax  = axes(h.fig);
h.img = imshow(cameraImage, 'Parent', h.ax);
hold(h.ax, 'on');
h.red     = plot(h.ax, nan, nan, 'r-', 'LineWidth', 1.5);
h.green   = plot(h.ax, nan, nan, 'g-', 'LineWidth', 1.5);
h.yellow  = plot(h.ax, nan, nan, 'y-', 'LineWidth', 1.5);
h.blue    = plot(h.ax, nan, nan, 'b-', 'LineWidth', 1.5);
h.unknown = plot(h.ax, nan, nan, 'w-', 'LineWidth', 1.5);
% Light tower (Scan the Code)
h.towerCrop = plot(h.ax, nan, nan, 'c--', 'LineWidth', 1);
h.towerBox  = plot(h.ax, nan, nan, 'm-', 'LineWidth', 2);
hold(h.ax, 'off');
end


function updateROIPlot(h, cameraImage, roi, stc)
% Property updates only.
if ~isempty(cameraImage)
    set(h.img, 'CData', cameraImage);

    % ---- Light tower: ROI searched (cyan) + detected panel box and color (magenta) ----
    if ~isempty(stc) && isfield(stc, 'roiRect') && ~isempty(stc.roiRect)
        r = stc.roiRect;                 % projected panel ROI
        set(h.towerCrop, 'XData', [r(1) r(1)+r(3) r(1)+r(3) r(1) r(1)], ...
                         'YData', [r(2) r(2) r(2)+r(4) r(2)+r(4) r(2)]);
    else
        set(h.towerCrop, 'XData', nan, 'YData', nan);
    end

    if ~isempty(stc) && isfield(stc, 'towerBox') && ~isempty(stc.towerBox)
        b = stc.towerBox;
        set(h.towerBox, 'XData', [b(1) b(1)+b(3) b(1)+b(3) b(1) b(1)], ...
                        'YData', [b(2) b(2) b(2)+b(4) b(2)+b(4) b(2)], ...
                        'Color', panelColor(stc.towerColor));
    else
        set(h.towerBox, 'XData', nan, 'YData', nan);
    end
end
if isempty(roi) || ~isfield(roi, 'boxes')
    return
end
names = ["red" "green" "yellow" "blue" "unknown"];
lines = [h.red h.green h.yellow h.blue h.unknown];
for c = 1:numel(names)
    rects = roi.boxes(roi.boxColor == names(c), :);
    x = nan;
    y = nan;
    for k = 1:size(rects, 1)
        r = rects(k, :);    % [x y w h]
        x = [x, r(1), r(1)+r(3), r(1)+r(3), r(1),      r(1), nan]; %#ok<AGROW>
        y = [y, r(2), r(2),      r(2)+r(4), r(2)+r(4), r(2), nan]; %#ok<AGROW>
    end
    set(lines(c), 'XData', x, 'YData', y);
end
h.ax.Title.String = sprintf('ROIs');
end

function rgb = panelColor(name)
% Box color for the light panel's color (magenta = box found, color not read)
switch name
    case "Red",   rgb = [1 0 0];
    case "Green", rgb = [0 1 0];
    case "Blue",  rgb = [0 0 1];
    case "Black", rgb = [0 0 0];
    otherwise,    rgb = [1 0 1];
end
end
