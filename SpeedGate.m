classdef SpeedGate
%SPEEDGATE  Speed Gate (timed): enter through a red/green A2 gate, go around
%   the blue A2 buoy, and leave back out through the same gate, fast.
%   The timer runs from the first gate crossing to the second one.
%
%   Called by the task manager in Autonomy.m (see AutonomyWiring.md):
%     [isReady, data.SpeedGate] = SpeedGate.findTask(state, objects, data.SpeedGate);
%     [data.goal, isComplete, data.SpeedGate] = ...
%         SpeedGate.autonomy(state, objects, data.nav, data.SpeedGate);
%   (init block: data.SpeedGate = [];)
%   Colors: ROI_Query colors A2 "red" / "yellow" / "green" (no blue: it
%   misread water as blue). The blue buoy therefore stays "unknown".
%
%   findTask - is the task ready to start? Ready when a SPEED GATE is seen:
%              two A2 buoys (confirmed tracks) that are
%                - between minGateWidth and maxGateWidth apart
%                - midpoint within findRange of the boat
%                - not yellow (notGateColors)
%                - AT LEAST ONE red or green (the other may be "unknown"),
%                  and the colors don't disagree (e.g. two reds)
%              The color fixes the direction: going IN, red is on port and
%              green on starboard. The closest such pair is kept in memory, so
%              autonomy starts with it. While the boat is still lining up
%              (state approach), the second buoy's color, once seen, is used
%              too.
%
%   autonomy - one step of the speed gate.
%     Inputs
%       state   - vehicle state (uses state.time, state.Pos)
%       objects - confirmed objects from Classify (uses id, className, center [E N])
%                 and ROI_Query (uses color: "red" / "green" / "yellow" / "unknown")
%       nav     - navigation status (data.nav, read only). Uses nav.arrived and
%                 nav.waypoint: a waypoint is reached when navigation says
%                 "arrived" for THAT waypoint.
%       memory  - task memory, as findTask left it (holds the gate).
%     Outputs
%       goal       - [N E yaw] goal for waypointControl, or [] (no goal)
%       isComplete - true when the boat is leaveDist out of the gate after
%                    the loop, OR timeout seconds since the task started.
%       memory     - updated task memory. Useful fields:
%                      memory.state      see States
%                      memory.gate       the speed gate: ids, a, b [E N], colors,
%                                        mid [E N], width, yaw (rad, entry direction),
%                                        dirFrom (always "colors" now)
%                      memory.gateSaved  the gate as it was when the boat went in
%                      memory.marker     the buoy to go around: id, EN [E N], color,
%                                        virtual (true = no buoy found, turned around)
%                      memory.timerStart / timerStop  s, gate crossings (NaN = not yet)
%
%   States
%     approach - (start state) drive to a staging point stageDist BEFORE the
%                gate on the entry side, facing through it (yaw given, so the
%                boat lines up). If the boat starts on the blue side, it first
%                goes around the end of the gate (2 side points) so it never
%                goes through the gate the wrong way. This part is NOT timed,
%                so the slow, careful line-up happens here. Arrived -> enter.
%     enter    - drive straight through the gate toward the forward point
%                (forwardDist past the gate, no final yaw, so no stop).
%                Boat center passedAlong past the gate line -> TIMER STARTS,
%                gate saved -> outbound.
%     outbound - keep driving to the forward point. Marker found -> loop.
%                Forward point reached with no marker: move it searchStep
%                farther (up to maxSearchDist). Still none: turn around where
%                it is and go straight to exit (no loop).
%     loop     - loopPoints waypoints on a half circle of loopRadius around the
%                marker (abeam, beyond, other abeam). Direction from loopDir
%                ("auto" = start on the side the boat is already on).
%                Each goal is pushed leadDist past its waypoint and the next
%                one is taken switchDist before arriving, so the boat keeps
%                its speed instead of stopping at every point. -> exit.
%     exit     - aim exactly through the gate midpoint (again pushed leadDist
%                past it). Boat center passedAlong out of the gate line ->
%                TIMER STOPS -> leave.
%     leave    - one waypoint leaveDist out of the gate, no yaw, so the whole
%                boat clears it. Reached (within switchDist) -> complete.
%   Marker (the "blue" buoy) search: an A2 whose color is still "unknown",
%   at least minMarkerAlong past the gate, at most maxMarkerDist (20 m) from
%   the gate midpoint, within maxMarkerAngle of straight ahead through the
%   gate, and within markerTrustRange of the boat (so a red/green/yellow buoy
%   has been colored by then). The most straight-ahead one wins. It is picked
%   again every frame until the loop starts, then locked.
%   Gate and marker positions are refreshed from their tracks every frame.
%
%   NOTE: settings are read once (first findTask call). Restart the sim after
%   editing them.

    methods (Static)

        function [isReady, M] = findTask(state, objects, M)
            % ---- First call: set up memory ----
            if isempty(M)
                M = initSpeedGate(defineSettings());
            end
            boatEN = [state.Pos(2) state.Pos(1)];   % [E N]

            gate    = findSpeedGate(objects, boatEN, M.settings);
            isReady = ~isempty(gate);
            if isReady
                M.gate = gate;
                fprintf("SpeedGate: gate found at t = %.1f s, ids [%d %d], width %.2f m, direction from %s\n", ...
                        state.time, gate.ids(1), gate.ids(2), gate.width, gate.dirFrom);
            end
        end

        function [goal, isComplete, M] = autonomy(state, objects, nav, M)
            % ---- Memory should come from findTask; fall back if it didn't ----
            if isempty(M)
                M = initSpeedGate(defineSettings());
            end
            s = M.settings;
            if isnan(M.taskStart)
                M.taskStart = state.time;
                fprintf("SpeedGate: started at t = %.1f s\n", state.time);
            end

            goal       = [];
            isComplete = false;
            boatEN     = [state.Pos(2) state.Pos(1)];   % [E N]

            % ---- Timeout: checked every frame ----
            if state.time - M.taskStart > s.timeout
                fprintf("SpeedGate: TIMEOUT after %.0f s in state %s\n", s.timeout, M.state);
                isComplete = true;
                return
            end

            [allEN, allIds, allClass, allColor] = objectArrays(objects);

            % ---- The gate: from findTask, or look for it now ----
            if isempty(M.gate)
                M.gate = findSpeedGate(objects, boatEN, s);
                if isempty(M.gate)
                    return                          % nothing to go to yet: no goal
                end
            else
                M.gate = refreshGate(M.gate, allEN, allIds, allColor, M.state == "approach");
            end
            g    = M.gate;
            fwd  = [sin(g.yaw) cos(g.yaw)];          % [E N], entry direction (toward blue)
            stbd = [cos(g.yaw) -sin(g.yaw)];         % [E N], starboard going in
            rel  = boatEN - g.mid;
            along = rel * fwd';                      % > 0: boat on the blue side
            lat   = rel * stbd';                     % > 0: boat on the green side

            % ---- The buoy to go around (an A2 whose color stays "unknown") ----
            %   Picked again every frame until the loop starts, so a buoy that
            %   turns out red/green/yellow (colored once the camera gets close)
            %   is dropped. Locked from the loop on, then only refreshed.
            if any(M.state == ["approach" "enter" "outbound"])
                oldId    = NaN;
                if ~isempty(M.marker), oldId = M.marker.id; end
                M.marker = findMarker(allEN, allIds, allClass, allColor, g, boatEN, s);
                if ~isempty(M.marker) && M.marker.id ~= oldId
                    fprintf("SpeedGate: marker = A2 id %d (%s), %.1f m past the gate\n", ...
                            M.marker.id, M.marker.color, (M.marker.EN - g.mid) * fwd');
                end
            elseif ~isempty(M.marker) && ~M.marker.virtual
                k = find(allIds == M.marker.id, 1);
                if ~isempty(k), M.marker.EN = allEN(k, :); end
            end

            % ---- State machine ----
            switch M.state

                case "approach"
                    % Boat on the blue side: go around the closer end of the gate
                    if M.aroundStep == 0 && along > 0
                        M.aroundStep = 1;
                        M.aroundSide = 1;
                        if lat < 0, M.aroundSide = -1; end
                        fprintf("SpeedGate: on the wrong side of the gate, going around it\n");
                    end

                    if any(M.aroundStep == [1 2])
                        sideOff = M.aroundSide * (g.width/2 + s.sideClear) * stbd;
                        if M.aroundStep == 1
                            pt = g.mid + sideOff + s.sideBack * fwd;   % beside the end, blue side
                        else
                            pt = g.mid + sideOff - s.sideBack * fwd;   % beside the end, entry side
                        end
                        goal = [pt(2) pt(1) NaN];
                        if norm(boatEN - pt) < s.switchDist || reached(nav, goal, s)
                            M.aroundStep = M.aroundStep + 1;           % 3 = done
                        end
                    else
                        stage = g.mid - s.stageDist * fwd;
                        goal  = [stage(2) stage(1) g.yaw];
                        if reached(nav, goal, s)
                            M.state = "enter";
                            fprintf("SpeedGate: staged at t = %.1f s, going in\n", state.time);
                        end
                    end

                case "enter"
                    fwdPt = g.mid + M.searchAlong * fwd;
                    goal  = [fwdPt(2) fwdPt(1) NaN];
                    if along >= s.passedAlong
                        M.timerStart = state.time;
                        M.gateSaved  = g;
                        M.state      = "outbound";
                        fprintf("SpeedGate: TIMER START at t = %.1f s (gate at [N %.2f, E %.2f])\n", ...
                                state.time, g.mid(2), g.mid(1));
                        if abs(lat) > g.width/2
                            fprintf("SpeedGate: WARNING crossed %.2f m off center (outside the buoys?)\n", lat);
                        end
                    end

                case "outbound"
                    fwdPt = g.mid + M.searchAlong * fwd;
                    goal  = [fwdPt(2) fwdPt(1) NaN];

                    if isempty(M.marker) && ...
                            (norm(boatEN - fwdPt) < s.switchDist || reached(nav, goal, s))
                        if M.searchAlong + s.searchStep <= s.maxSearchDist
                            M.searchAlong = M.searchAlong + s.searchStep;
                            fprintf("SpeedGate: no marker yet, searching to %.0f m\n", M.searchAlong);
                        else
                            if isempty(M.marker)
                                % Nothing to go around: turn around right here
                                % and head out (no loop, so nothing goes past
                                % the farthest explore point)
                                M.marker  = struct('id', NaN, 'EN', boatEN, ...
                                                   'color', "none", 'virtual', true);
                                M.legFrom = boatEN;
                                M.state   = "exit";
                                fprintf("SpeedGate: WARNING no marker found by %.0f m, turning around here\n", ...
                                        M.searchAlong);
                                goal = leadGoal(M.legFrom, g.mid, s.leadDist);
                            end
                        end
                    end

                    if ~isempty(M.marker) && M.state == "outbound"
                        u = loopAxis(M.marker.EN, g, fwd);
                        M.loopSide = chooseSide(boatEN, M.marker.EN, u, s);
                        M.loopIdx  = 1;
                        M.legFrom  = boatEN;
                        M.state    = "loop";
                        dirs = ["counter-clockwise" "clockwise"];
                        fprintf("SpeedGate: going around %s, at t = %.1f s\n", ...
                                dirs((M.loopSide + 3) / 2), state.time);
                    end

                case "loop"
                    u  = loopAxis(M.marker.EN, g, fwd);
                    W  = loopPoints(M.marker.EN, u, M.loopSide, s);
                    to = W(M.loopIdx, :);
                    tg = clampAlong([to(2) to(1) NaN], g, fwd, s.maxGoalAlong);
                    to = [tg(2) tg(1)];                                % waypoint itself too
                    goal = leadGoal(M.legFrom, to, s.leadDist);
                    goal = clampAlong(goal, g, fwd, s.maxGoalAlong);   % never far out
                    if legDone(boatEN, M.legFrom, to, s)
                        M.legFrom = to;
                        M.loopIdx = M.loopIdx + 1;
                        if M.loopIdx > size(W, 1)
                            M.state = "exit";
                            fprintf("SpeedGate: around the buoy at t = %.1f s, heading out\n", state.time);
                            goal = leadGoal(M.legFrom, g.mid, s.leadDist);
                        end
                    end

                case "exit"
                    % Aim through the exact midpoint (the line from the last
                    % loop point passes through it), pushed leadDist past it
                    goal = leadGoal(M.legFrom, g.mid, s.leadDist);
                    if along <= -s.passedAlong
                        M.timerStop = state.time;
                        M.state     = "leave";
                        fprintf("SpeedGate: TIMER STOP at t = %.1f s -> run time %.1f s\n", ...
                                state.time, M.timerStop - M.timerStart);
                        if abs(lat) > g.width/2
                            fprintf("SpeedGate: WARNING crossed %.2f m off center (outside the buoys?)\n", lat);
                        end
                    end

                case "leave"
                    out  = g.mid - s.leaveDist * fwd;
                    goal = [out(2) out(1) NaN];
                    if norm(boatEN - out) < s.switchDist || reached(nav, goal, s)
                        fprintf("SpeedGate: complete at t = %.1f s\n", state.time);
                        isComplete = true;
                    end
            end
        end

    end
end


%% ========================================================================
%  LOCAL FUNCTIONS (only SpeedGate's methods can call these)
%  ========================================================================

%% SETTINGS - every tuning number lives here
function s = defineSettings()

% Which buoys
s.gateClass   = "A2";     % class of the red/green gate buoys (Classify.m)
s.markerClass = "A2";     % class of the buoy to go around
s.markerColor = "unknown";  % its color: ROI_Query has no blue for A2, so the blue
                            %    buoy never gets red/green/yellow and stays "unknown"

% What makes a speed gate (findTask)
s.minGateWidth = 1.5;     % m, gate is 6-10 ft = 1.83-3.05 m, plus margin
s.maxGateWidth = 4.0;     % m
s.findRange    = 30;      % m, gate midpoint must be this close to the boat
s.notGateColors = "yellow";  % A2s this color are never gate buoys. One gate buoy
                             %    may be "unknown", but at least one must be red/green

% Lining up (not timed)
s.stageDist = 3.0;        % m, staging point this far before the gate (entry side)
s.sideClear = 2.5;        % m, going around: side points this far past the end buoy
s.sideBack  = 2.0;        % m, going around: side points this far off the gate line

% Gate crossings
s.passedAlong = 0.5;      % m, boat center this far past the gate line = crossed

% Going out and finding the blue buoy
s.forwardDist    = 10;    % m, forward waypoint this far past the gate (YOUR SETTING)
s.searchStep     = 5;     % m, no blue at the forward point: move it this much farther
s.maxSearchDist  = 20;    % m, ...up to here (farthest explore point)
s.minMarkerAlong = 3;     % m, marker must be at least this far past the gate
s.maxMarkerDist  = 20;    % m, a marker farther than this from the gate midpoint
                          %    (straight line) is IGNORED, even if seen
s.maxMarkerAngle = 30;    % deg, marker within this of straight ahead through the
                          %    gate (seen from the gate midpoint)
s.markerTrustRange = 12;  % m, marker must be this close to the BOAT: closer than
                          %    ROI_Query's 15 m color range, so a red/green/yellow
                          %    buoy has had time to get its color and is skipped

% Going around
s.loopDir    = "auto";    % "cw", "ccw", or "auto" (start on the side the boat is on)
s.loopRadius = 3.5;       % m, waypoints this far from the buoy center
s.loopPoints = 3;         % waypoints on the half circle (3 = abeam, beyond, abeam)
s.maxGoalAlong = 24;      % m, no loop goal is ever farther past the gate than this
                          %    (blue at 20 m + loopRadius + 0.5); keeps the pushed
                          %    "lead" goal from sitting way out past the buoy

% Speed: keep moving through waypoints
s.leadDist   = 3.0;       % m, each goal is pushed this far past its waypoint, so the
                          %    boat stays at full throttle (0 = stop at every point)
s.switchDist = 1.0;       % m, take the next waypoint this close to the current one
                          %    (must be > data.nav.CEP99)

% Leaving
s.leaveDist = 4.0;        % m, last waypoint this far out of the gate (no yaw)

% Navigation match
s.goalTol = 0.5;          % m, nav.waypoint within this of the goal = same goal
                          %    (matches data.nav.goalTol)

% Give up
s.timeout = 80;           % s since the task started -> complete

end


%% SETUP
function M = initSpeedGate(s)
M.settings    = s;
M.state       = "approach";   % start state
M.gate        = [];
M.gateSaved   = [];
M.marker      = [];
M.aroundStep  = 0;            % 0 = not needed, 1-2 = side points, 3 = done
M.aroundSide  = 1;
M.searchAlong = s.forwardDist;   % m, forward waypoint distance past the gate
M.loopSide    = 1;            % 1 = clockwise (buoy on starboard), -1 = counter-clockwise
M.loopIdx     = 1;
M.legFrom     = [];           % [E N], start of the current leg
M.taskStart   = NaN;          % s, first autonomy call (timeout clock)
M.timerStart  = NaN;          % s, first gate crossing
M.timerStop   = NaN;          % s, second gate crossing
end


%% REACHED - navigation arrived at THIS goal
function tf = reached(nav, goal, s)
tf = nav.arrived && ~isempty(nav.waypoint) && ...
     norm(nav.waypoint(:)' - goal(1:2)) <= s.goalTol;
end


%% OBJECTS - flat arrays of every confirmed object
function [EN, ids, cls, colors] = objectArrays(objects)
EN = zeros(0, 2);  ids = zeros(0, 1);  cls = strings(0, 1);  colors = strings(0, 1);
if isempty(objects)
    return
end
EN  = vertcat(objects.center);   % [E N]
ids = [objects.id]';
cls = [objects.className]';
if isfield(objects, 'color')
    colors = [objects.color]';
else
    colors = repmat("unknown", numel(ids), 1);
end
end


%% GATE SELECTION - closest pair of A2 buoys a gate width apart, with at
%  least one red or green so the direction is certain
function gate = findSpeedGate(objects, boatEN, s)
gate = [];
if isempty(objects)
    return
end
[EN, ids, cls, colors] = objectArrays(objects);
isA2 = cls == s.gateClass;
if ~any(isA2 & ismember(colors, ["red" "green"]))
    return                                    % cheap exit on most frames
end
% A2s, minus any whose color is CLEARLY something a gate buoy isn't
cand = find(isA2 & ~ismember(colors, s.notGateColors));
n = numel(cand);

best = inf;
for i = 1:n-1
    for j = i+1:n
        a = cand(i);  b = cand(j);
        width = norm(EN(b, :) - EN(a, :));
        if width < s.minGateWidth || width > s.maxGateWidth
            continue
        end
        d = norm(0.5 * (EN(a, :) + EN(b, :)) - boatEN);
        if d > s.findRange || d >= best
            continue
        end
        g.ids    = [ids(a) ids(b)];
        g.a      = EN(a, :);
        g.b      = EN(b, :);
        g.colors = [colors(a) colors(b)];
        yawC     = colorYaw(g);               % NaN: no red/green, or they disagree
        if isnan(yawC)
            continue
        end
        g         = gateGeometry(g, yawC);
        g.yaw     = yawC;
        g.dirFrom = "colors";
        best = d;
        gate = g;
    end
end
end


%% GEOMETRY - midpoint, width, and the gate's perpendicular closest to refYaw
%  (refYaw NaN: the perpendicular with buoy b on starboard)
function gate = gateGeometry(gate, refYaw)
lineVec    = gate.b - gate.a;                 % [E N]
gate.width = hypot(lineVec(1), lineVec(2));
gate.mid   = 0.5 * (gate.a + gate.b);
r = lineVec / max(gate.width, eps);
% starboard of yaw is [cos(yaw) -sin(yaw)] in [E N], so yaw = atan2(-rN, rE)
yaw = atan2(-r(2), r(1));                     % rad, NED, b on starboard
if ~isnan(refYaw) && abs(wrapToPi(yaw - refYaw)) > pi/2
    yaw = wrapToPi(yaw + pi);                 % keep the same direction through
end
gate.yaw = yaw;
end


%% COLOR YAW - entry yaw from whatever colors are known (red port, green starboard)
%  NaN if no color is known, or the colors disagree
function yaw = colorYaw(gate)
yaw = NaN;
% score > 0: b is on starboard; < 0: a is on starboard
score = (gate.colors(1) == "red") + (gate.colors(2) == "green") ...
      - (gate.colors(1) == "green") - (gate.colors(2) == "red");
if score == 0
    return
end
g = gateGeometry(gate, NaN);                  % yaw with b on starboard
yaw = g.yaw;
if score < 0
    yaw = wrapToPi(yaw + pi);
end
end


%% REFRESH - update the gate's buoys (and colors) from their tracks
%  A lost track keeps its last spot. The direction through the gate never flips,
%  except by colors while the boat is still lining up (canReorient).
function gate = refreshGate(gate, EN, ids, colors, canReorient)
k = find(ids == gate.ids(1), 1);
if ~isempty(k), gate.a = EN(k, :); gate.colors(1) = colors(k); end
k = find(ids == gate.ids(2), 1);
if ~isempty(k), gate.b = EN(k, :); gate.colors(2) = colors(k); end
gate = gateGeometry(gate, gate.yaw);

if canReorient
    yawC = colorYaw(gate);
    if ~isnan(yawC)
        if gate.dirFrom ~= "colors" && abs(wrapToPi(yawC - gate.yaw)) > pi/2
            fprintf("SpeedGate: colors seen, entering from the other side\n");
        end
        gate.yaw     = yawC;
        gate.dirFrom = "colors";
    end
end
end


%% MARKER - the buoy to go around: an A2 still colored "unknown" (not red,
%  green or yellow), roughly straight ahead through the gate
function marker = findMarker(EN, ids, cls, colors, gate, boatEN, s)
marker = [];
if isempty(ids)
    return
end
fwd   = [sin(gate.yaw) cos(gate.yaw)];
stbd  = [cos(gate.yaw) -sin(gate.yaw)];
rel   = EN - gate.mid;
along = rel * fwd';
lat   = rel * stbd';
ang   = atan2(abs(lat), along);               % rad off the entry direction
ok = cls == s.markerClass & colors == s.markerColor & ...
     along >= s.minMarkerAlong & ...
     hypot(rel(:, 1), rel(:, 2)) <= s.maxMarkerDist & ...
     ang <= deg2rad(s.maxMarkerAngle) & ...
     hypot(EN(:, 1) - boatEN(1), EN(:, 2) - boatEN(2)) <= s.markerTrustRange & ...
     ~ismember(ids, gate.ids);
if ~any(ok)
    return
end
cand = find(ok);
[~, k] = min(ang(cand));                      % most straight ahead wins
k = cand(k);
marker = struct('id', ids(k), 'EN', EN(k, :), 'color', colors(k), 'virtual', false);
end


%% LOOP AXIS - unit vector from the gate midpoint to the marker
function u = loopAxis(markerEN, gate, fwd)
u = markerEN - gate.mid;
n = norm(u);
if n < eps
    u = fwd;
else
    u = u / n;
end
end


%% LOOP SIDE - 1 = clockwise (start on the left), -1 = counter-clockwise
function side = chooseSide(boatEN, markerEN, u, s)
switch s.loopDir
    case "cw"
        side = 1;
    case "ccw"
        side = -1;
    otherwise
        % Start on the side of the gate->marker line the boat is already on,
        % so it doesn't cut across in front of the buoy
        left = [-u(2) u(1)];                  % [E N], left of u
        if (boatEN - markerEN) * left' >= 0
            side = 1;
        else
            side = -1;
        end
end
end


%% LOOP POINTS - half circle around the marker: first abeam, beyond, other abeam
function W = loopPoints(markerEN, u, side, s)
left  = [-u(2) u(1)];
first = side * left;                          % side = 1: left first = clockwise
th    = linspace(0, pi, max(s.loopPoints, 2))';
W     = markerEN + s.loopRadius * (cos(th) * first + sin(th) * u);   % [E N], one row each
end


%% LEAD GOAL - waypoint "to", pushed lead meters further along from->to
function goal = leadGoal(from, to, lead)
d = to - from;
n = norm(d);
if n > eps
    to = to + lead * d / n;
end
goal = [to(2) to(1) NaN];                     % [N E yaw], no final yaw
end


%% CLAMP - pull a goal back so it is at most maxAlong past the gate
function goal = clampAlong(goal, gate, fwd, maxAlong)
EN = [goal(2) goal(1)];
along = (EN - gate.mid) * fwd';
if along > maxAlong
    EN = EN - (along - maxAlong) * fwd;
    goal(1:2) = [EN(2) EN(1)];
end
end


%% LEG DONE - close to the waypoint, or already past it along the leg
function tf = legDone(boatEN, from, to, s)
d = to - from;
n = norm(d);
tf = norm(boatEN - to) < s.switchDist;
if ~tf && n > eps
    tf = (boatEN - from) * (d / n)' >= n;
end
end
