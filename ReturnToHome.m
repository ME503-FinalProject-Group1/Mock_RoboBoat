classdef ReturnToHome
%RETURNTOHOME  Return To Home: after the other tasks, go back through the
%   home gate (two black A0 buoys near the start) and finish at the start point.
%
%   Called by the task manager in Autonomy.m (see AutonomyWiring.md):
%     [isReady, data.ReturnToHome] = ReturnToHome.findTask(state, objects, data.ReturnToHome);
%     [data.goal, isComplete, data.ReturnToHome] = ...
%         ReturnToHome.autonomy(state, objects, data.nav, data.ReturnToHome);
%   (init block: data.ReturnToHome = [];)
%
%   findTask - is the task ready to start?
%              FIRST call (the first frame of the run, before any track is
%              confirmed, so every task's findTask runs): records the boat's
%              start point [N E] and start time in memory.
%              Ready when readyTime seconds of sim time have passed since then
%              (default 240 s = 4 min).
%
%   autonomy - one step of the return.
%     Inputs
%       state   - vehicle state (uses state.time, state.Pos, state.rot(3) for yaw)
%       objects - confirmed objects from Classify (uses id, className, center [E N])
%                 and ROI_Query (uses color only if s.excludeRedGreen is true)
%       nav     - navigation status (data.nav, read only). Uses nav.arrived and
%                 nav.waypoint: a waypoint is reached when navigation says
%                 "arrived" for THAT waypoint.
%       memory  - task memory, as findTask left it (holds the start point).
%     Outputs
%       goal       - [N E yaw] goal for waypointControl, or [] (no goal)
%       isComplete - false by default: the boat HOLDS the start point when
%                    done (state "done"), because a completed task hands the
%                    boat back to search.m, which would drive it away.
%                    Set s.completeWhenHome = true to return true at home.
%                    Timeout (timeout s since the task started, gate not passed)
%                    skips the gate and drives straight home.
%       memory     - updated task memory. Useful fields:
%                      memory.startNE   [N E] start point recorded at t = startTime
%                      memory.state     see States
%                      memory.gate      home gate (ids, a, b, mid [E N], width, yaw) or []
%                      memory.taskStart s, when autonomy first ran (for the timeout)
%
%   Home gate = the ISOLATED pair of A0 buoys closest to the start point:
%     - both A0, between minGateWidth and maxGateWidth apart
%     - midpoint within maxHomeDist of the start point
%     - no other confirmed object within isolationRadius of either buoy
%     - (optional) neither buoy colored red/green (excludeRedGreen)
%   Gate yaw = perpendicular to the buoy line, pointing TOWARD the start side,
%   so the boat enters from the far side and exits on the start side.
%
%   States
%     goHome    - (start state) drive to the start point, looking for the home
%                 gate every frame. Gate found -> approach.
%                 Arrived at start with no gate -> scan.
%     scan      - hold the start point and turn scanStepDeg at a time (the LiDAR
%                 only looks forward) until the gate is found -> approach.
%     approach  - drive to a staging point stageDist on the FAR side of the gate,
%                 facing through it. If the boat is on the start side, it first
%                 goes around the end of the gate (side point) so it doesn't
%                 cut through the gate the wrong way. Arrived -> throughGate.
%     throughGate - drive to passDist past the gate midpoint, facing through it.
%                 Boat center passedAlong past the gate line -> returnStart.
%     returnStart - drive to the start point. Arrived -> done.
%     done      - hold the start point (isComplete only if s.completeWhenHome).
%   Gate buoy positions are refreshed from their tracks every frame.
%
%   NOTE: settings are read once (first findTask call). Restart the sim after
%   editing them.

    methods (Static)

        function [isReady, M] = findTask(state, objects, M) %#ok<INUSL>
            % ---- First call: record where home is ----
            if isempty(M)
                M = initReturnToHome(defineSettings(), state);
            end
            isReady = state.time - M.startTime >= M.settings.readyTime;
            if isReady
                fprintf("ReturnToHome: ready at t = %.1f s, home = [N %.2f, E %.2f]\n", ...
                        state.time, M.startNE(1), M.startNE(2));
            end
        end

        function [goal, isComplete, M] = autonomy(state, objects, nav, M)
            % ---- Memory should come from findTask; fall back if it didn't ----
            if isempty(M)
                M = initReturnToHome(defineSettings(), state);
                fprintf("ReturnToHome: WARNING no start point recorded, using current position\n");
            end
            s = M.settings;
            if isnan(M.taskStart)
                M.taskStart = state.time;
                fprintf("ReturnToHome: started at t = %.1f s\n", state.time);
            end

            goal       = [];
            isComplete = false;

            boatEN  = [state.Pos(2) state.Pos(1)];      % [E N]
            startEN = [M.startNE(2) M.startNE(1)];      % [E N]
            homeGoal = [M.startNE NaN];                 % [N E yaw]

            % ---- Timeout: checked every frame. Skip the gate, go straight home.
            if state.time - M.taskStart > s.timeout && ...
                    ~any(M.state == ["returnStart" "done"])
                fprintf("ReturnToHome: TIMEOUT after %.0f s in state %s, going straight home\n", ...
                        s.timeout, M.state);
                M.state = "returnStart";
            end

            [EN, ids, colors, allEN, allIds] = homeCandidates(objects, s);

            % ---- Look for the gate until one is locked ----
            if isempty(M.gate) && any(M.state == ["goHome" "scan"])
                gate = findHomeGate(EN, ids, colors, allEN, allIds, startEN, s);
                if ~isempty(gate)
                    M.gate  = gate;
                    M.state = "approach";
                    M.aroundDone = false;
                    fprintf("ReturnToHome: home gate found, ids [%d %d], width %.2f m, %.1f m from start\n", ...
                            gate.ids(1), gate.ids(2), gate.width, norm(gate.mid - startEN));
                end
            elseif ~isempty(M.gate)
                M.gate = refreshGate(M.gate, allEN, allIds, startEN);
            end

            % ---- State machine ----
            switch M.state

                case "goHome"
                    goal = homeGoal;
                    if reached(nav, goal, s)
                        M.state   = "scan";
                        M.scanYaw = state.rot(3);
                        fprintf("ReturnToHome: at start, no gate yet -> scanning\n");
                    end

                case "scan"
                    goal = [M.startNE M.scanYaw];
                    if reached(nav, goal, s)
                        M.scanYaw = wrapToPi(M.scanYaw + deg2rad(s.scanStepDeg));
                        goal = [M.startNE M.scanYaw];
                    end

                case "approach"
                    g     = M.gate;
                    fwd   = [sin(g.yaw) cos(g.yaw)];      % [E N], toward start side
                    along = (boatEN - g.mid) * fwd';      % > 0: boat on the start side

                    if ~M.aroundDone && along > -s.stageDist/2
                        % Go around the closer end of the gate, staying on the far side
                        lineDir = (g.b - g.a) / max(g.width, eps);
                        if (boatEN - g.mid) * lineDir' >= 0, side = 1; else, side = -1; end
                        sidePt = g.mid + side * (g.width/2 + s.sideClear) * lineDir ...
                                       - s.sideBack * fwd;
                        goal = [sidePt(2) sidePt(1) NaN];
                        if reached(nav, goal, s) || along < -s.sideBack
                            M.aroundDone = true;
                        end
                    else
                        M.aroundDone = true;
                        stage = g.mid - s.stageDist * fwd;
                        goal  = [stage(2) stage(1) g.yaw];
                        if reached(nav, goal, s)
                            M.state = "throughGate";
                            fprintf("ReturnToHome: staged, going through the gate at t = %.1f s\n", state.time);
                        end
                    end

                case "throughGate"
                    g    = M.gate;
                    fwd  = [sin(g.yaw) cos(g.yaw)];
                    wp   = g.mid + s.passDist * fwd;
                    goal = [wp(2) wp(1) g.yaw];
                    if (boatEN - g.mid) * fwd' >= s.passedAlong
                        M.state = "returnStart";
                        fprintf("ReturnToHome: through the home gate at t = %.1f s\n", state.time);
                        goal = homeGoal;
                    end

                case "returnStart"
                    goal = homeGoal;
                    if reached(nav, goal, s)
                        fprintf("ReturnToHome: back at start at t = %.1f s, holding\n", state.time);
                        M.state    = "done";
                        isComplete = s.completeWhenHome;
                    end

                case "done"
                    goal       = homeGoal;
                    isComplete = s.completeWhenHome;
            end
        end

    end
end


%% ========================================================================
%  LOCAL FUNCTIONS (only ReturnToHome's methods can call these)
%  ========================================================================

%% SETTINGS - every tuning number lives here
function s = defineSettings()

% When to start
s.readyTime = 240;        % s of sim time since the run started -> ready (4 min)

% Which buoys make the home gate
s.buoyClass       = "A0";     % small black buoys (Classify.m has no black class)
s.excludeRedGreen = false;    % true: skip buoys ROI_Query calls red/green. Off by
                              %    default: color isn't reliable yet.
s.minGateWidth    = 1.5;      % m, sample map gate is ~2.6 m wide
s.maxGateWidth    = 4.0;      % m
s.maxHomeDist     = 15;       % m, gate midpoint must be this close to the start point
s.isolationRadius = 3.0;      % m, no other object this close to either buoy

% Getting through
s.stageDist   = 3.0;      % m, staging point this far on the FAR side of the gate
s.sideClear   = 2.5;      % m, side point this far past the end buoy (going around)
s.sideBack    = 1.5;      % m, side point this far toward the far side
s.passDist    = 1.5;      % m, waypoint this far past the gate midpoint (start side)
s.passedAlong = 0.5;      % m, boat this far past the gate line = gate passed
                          %    (must be < passDist)
s.goalTol     = 0.5;      % m, nav.waypoint within this of the goal = same goal
                          %    (matches data.nav.goalTol)

% Searching at the start point
s.scanStepDeg = 90;       % deg, turn this much each step while scanning

% Give up / finish
s.timeout          = 180;    % s since the task started -> skip the gate, go straight home
s.completeWhenHome = false;  % false: hold the start point forever when done
                             % true: report complete (search.m takes over after!)

end


%% SETUP - called on the very first findTask call (start of the run)
function M = initReturnToHome(s, state)
M.settings   = s;
M.startNE    = state.Pos(1:2);   % [N E] home
M.startYaw   = state.rot(3);     % rad, heading at start (for reference/plots)
M.startTime  = state.time;       % s, readyTime is counted from here
M.taskStart  = NaN;              % s, set on the first autonomy call
M.state      = "goHome";
M.gate       = [];
M.aroundDone = false;
M.scanYaw    = NaN;
end


%% REACHED - navigation arrived at THIS goal
function tf = reached(nav, goal, s)
tf = nav.arrived && ~isempty(nav.waypoint) && ...
     norm(nav.waypoint(:)' - goal(1:2)) <= s.goalTol;
end


%% CANDIDATES - A0 buoys that could be in the home gate, plus every object
function [EN, ids, colors, allEN, allIds] = homeCandidates(objects, s)
EN     = zeros(0, 2);  ids    = zeros(0, 1);  colors = strings(0, 1);
allEN  = zeros(0, 2);  allIds = zeros(0, 1);
if isempty(objects)
    return
end

allEN  = vertcat(objects.center);   % [E N]
allIds = [objects.id]';

isBuoy = [objects.className]' == s.buoyClass;
EN  = allEN(isBuoy, :);
ids = allIds(isBuoy);
if isfield(objects, 'color')
    colors = [objects(isBuoy).color]';
else
    colors = repmat("unknown", numel(ids), 1);
end
end


%% GATE SELECTION - isolated A0 pair whose midpoint is closest to the start
function gate = findHomeGate(EN, ids, colors, allEN, allIds, startEN, s)
gate = [];

if s.excludeRedGreen
    keep   = ~ismember(colors, ["red" "green"]);
    EN     = EN(keep, :);
    ids    = ids(keep);
end

n = size(EN, 1);
if n < 2
    return
end

bestDist = inf;
for i = 1:n-1
    for j = i+1:n
        lineVec = EN(j, :) - EN(i, :);
        width   = hypot(lineVec(1), lineVec(2));
        if width < s.minGateWidth || width > s.maxGateWidth
            continue
        end

        mid = 0.5 * (EN(i, :) + EN(j, :));
        d   = norm(mid - startEN);
        if d > s.maxHomeDist || d >= bestDist
            continue
        end

        % Isolated: nothing else near either buoy
        others = ~ismember(allIds, [ids(i) ids(j)]);
        oEN    = allEN(others, :);
        if ~isempty(oEN)
            dI = hypot(oEN(:, 1) - EN(i, 1), oEN(:, 2) - EN(i, 2));
            dJ = hypot(oEN(:, 1) - EN(j, 1), oEN(:, 2) - EN(j, 2));
            if any(dI < s.isolationRadius | dJ < s.isolationRadius)
                continue
            end
        end

        bestDist   = d;
        gate.ids   = [ids(i) ids(j)];
        gate.a     = EN(i, :);
        gate.b     = EN(j, :);
        gate       = gateGeometry(gate, startEN);
    end
end
end


%% REFRESH - update the locked gate's buoys from their tracks
function gate = refreshGate(gate, allEN, allIds, startEN)
k = find(allIds == gate.ids(1), 1);
if ~isempty(k), gate.a = allEN(k, :); end
k = find(allIds == gate.ids(2), 1);
if ~isempty(k), gate.b = allEN(k, :); end
gate = gateGeometry(gate, startEN);
end


%% GEOMETRY - midpoint, width, and yaw pointing toward the start side
function gate = gateGeometry(gate, startEN)
lineVec    = gate.b - gate.a;
gate.mid   = 0.5 * (gate.a + gate.b);
gate.width = hypot(lineVec(1), lineVec(2));

yaw = wrapToPi(atan2(lineVec(1), lineVec(2)) - pi/2);   % one perpendicular (NED)
fwd = [sin(yaw) cos(yaw)];                              % [E N]
if (startEN - gate.mid) * fwd' < 0
    yaw = wrapToPi(yaw + pi);                           % flip to face the start side
end
gate.yaw = yaw;
end
