classdef FollowThePath
%FOLLOWTHEPATH  Go through a channel of A0 buoy gates, avoiding obstacles.
%
%   Called by the task manager in Autonomy.m:
%     [isReady, data.FollowThePath] = FollowThePath.findTask(state, objects, data.FollowThePath);
%     [data.goal, isComplete, data.FollowThePath] = ...
%         FollowThePath.autonomy(state, objects, data.nav, data.FollowThePath);
%   (init block: data.FollowThePath = [];)
%
%   findTask - is the task ready to start? Ready when the ENTRANCE gate is
%              found (and keeps being found for entranceHoldTime):
%                - a red A0 and a green A0 near the boat, a gate width apart
%                - its direction comes from the colors (red left, green right)
%                - NO A0 in the rectangle behind it (outside the channel)
%                - at least one A0 in the rectangle ahead of it (the channel;
%                  this also rules out the exit gate, whose empty side is ahead)
%              The entrance is kept in memory, so autonomy drives to it first.
%
%   autonomy - one step of the gate cycle: findGate -> navigate -> findGate ...
%     Inputs
%       state   - vehicle state (uses state.time, state.Pos, state.rot(3) for yaw)
%       objects - confirmed objects from Classify (uses id, className, center [E N])
%                 and ROI_Query (uses color: "red" / "green" / "unknown")
%       nav     - navigation status (data.nav, read only). Uses nav.arrived and
%                 nav.waypoint: a gate is reached when navigation says "arrived"
%                 (within CEP99 AND turned to the gate yaw) for THIS gate.
%       memory  - task memory. [] the first time, then whatever autonomy
%                 returned last time.
%     Outputs
%       goal       - [N E yaw] goal for waypointControl (yaw = straight through
%                    the gate), or [] (no goal: thrusters off)
%       isComplete - true when the task is done: maxGates reached, OR no gate
%                    reached for gateTimeout seconds.
%       memory     - updated task memory. Useful fields:
%                      memory.state       "findGate" / "navigate"
%                      memory.gate        current gate (ids, left, right, mid [E N], width, yaw) or []
%                      memory.gatesPassed number of gates reached
%                      memory.usedIds     track ids of buoys already gone through (never reused)
%
%   States (cycle: findGate -> navigate -> findGate -> ...)
%     findGate - (start state) among UNUSED A0 buoys within nearRadius of the
%                boat, every pair between minGateWidth and maxGateWidth wide,
%                RED on the left and GREEN on the right (useColors), whose
%                perpendicular is within yawGate of the REFERENCE yaw is
%                a gate; the NEAREST one wins (midpoint closest
%                to the reference point; near-ties -> narrowest). Reference =
%                the previous gate's yaw and midpoint (boat's yaw and position
%                for the first gate). The gate's yaw is the perpendicular
%                pointing along the reference yaw.
%                Found -> navigate. None -> stay, with NO goal (the boat only
%                moves when there is a gate to go to).
%     navigate - drive to the gate midpoint and face through it (held fixed;
%                obstacle avoidance handles anything in the way). Navigation
%                "arrived" at this gate -> both buoys are marked used, its yaw
%                becomes the next reference -> findGate.
%
%   NOTE: settings are read once on the first autonomy call. Restart the sim
%   after editing them.

    methods (Static)

        function [isReady, F] = findTask(state, objects, F)
            % ---- First call: set up memory ----
            if isempty(F)
                F = initFollowPath(defineSettings());
            end
            s = F.settings;
            isReady = false;

            boatEN = [state.Pos(2) state.Pos(1)];   % [E N]

            % Look for the entrance among every confirmed A0
            [allEN, allId, allColor] = allBuoys(objects, s);
            entrance = findEntrance(allEN, allId, allColor, boatEN, s);

            if isempty(entrance)
                F.entranceIds   = [];               % nothing found: reset the hold timer
                F.entranceSince = NaN;
                return
            end

            % Same entrance as last frame? Then keep timing it; if not, restart
            if isequal(sort(entrance.ids), sort(F.entranceIds))
                heldFor = state.time - F.entranceSince;
            else
                F.entranceIds   = entrance.ids;
                F.entranceSince = state.time;
                heldFor = 0;
            end

            % Found long enough: ready. autonomy starts by driving to it, and
            % the timeout only starts once the entrance is reached.
            if heldFor >= s.entranceHoldTime
                isReady        = true;
                F.gate         = entrance;
                % Drive-to point: moved back out of the channel, once, so the
                % boat aligns with room around it instead of between the buoys
                fwd            = [sin(entrance.yaw) cos(entrance.yaw)];
                F.gate.goal    = entrance.mid - fwd * s.entranceBackoff;
                F.state        = "navigate";
                F.lastGateTime = NaN;
            end
        end

        function [goal, isComplete, F] = autonomy(state, objects, nav, F)
            % ---- First call: set up memory ----
            if isempty(F)
                F = initFollowPath(defineSettings());
                F.lastGateTime = state.time;   % timeout clock starts with the task
            end
            s = F.settings;

            isComplete = false;

            boatEN = [state.Pos(2) state.Pos(1)];   % [E N]
            yaw    = state.rot(3);

            % ---- Timeout: too long since the last gate -> exit the channel.
            %      Checked every frame, since a timeout is exactly the case where
            %      no arrival happens. Off (NaN) while driving to the entrance
            %      and during the exit leg.
            if ~isnan(F.lastGateTime) && state.time - F.lastGateTime > s.gateTimeout
                if isempty(F.lastGateMid)
                    isComplete = true;      % never reached a gate: nothing to exit from
                else
                    F = startExit(F, s);
                end
            end

            % ---- State machine ----
            switch F.state

                case "findGate"
                    % Candidates: A0 buoys near the boat that haven't been used yet
                    [nearEN, nearId, nearColor] = nearbyBuoys(objects, boatEN, s);
                    unused    = ~ismember(nearId, F.usedIds);
                    nearEN    = nearEN(unused, :);
                    nearId    = nearId(unused);
                    nearColor = nearColor(unused);

                    % References: the previous gate's yaw and midpoint (the waypoint the
                    % boat is sitting on), so a drifting boat can't pick a sideways pair
                    % or measure "nearest" from where it drifted to. First gate: no
                    % previous gate yet, so the boat's yaw and position.
                    if isempty(F.lastGateMid)
                        refYaw = yaw;
                        refEN  = boatEN;
                    else
                        refYaw = F.lastGateYaw;
                        refEN  = F.lastGateMid;
                    end

                    % Nearest pair that passes the yaw gate
                    gate = findGate(nearEN, nearId, nearColor, refYaw, refEN, s);

                    if isempty(gate)
                        % No new gate yet: hold the last waypoint
                        if isempty(F.lastGoal)
                            goal = [];
                        else
                            goal = [F.lastGoal(2) F.lastGoal(1) F.lastGateYaw];
                        end
                    else
                        F.gate  = gate;
                        F.state = "navigate";
                        goal = [F.gate.goal(2) F.gate.goal(1) F.gate.yaw];
                    end

                case "navigate"
                    % Drive to the gate midpoint, facing through the gate
                    goal = [F.gate.goal(2) F.gate.goal(1) F.gate.yaw];

                    % Reached it: navigation says "arrived" (within CEP99 and turned to
                    % the gate yaw). nav is from LAST frame (this task runs before
                    % waypointControl), so also check that the arrival is for THIS gate's
                    % goal, not one left over from the previous gate.
                    % Then its buoys are used up -> look for the next gate.
                    forThisGate = ~isempty(nav.waypoint) && ...
                                  norm(nav.waypoint - [F.gate.goal(2) F.gate.goal(1)]) < 0.01;
                    if nav.arrived && forThisGate
                        F.usedIds     = [F.usedIds F.gate.ids];
                        F.lastGateYaw = F.gate.yaw;     % next gate is judged against these
                        F.lastGateMid = F.gate.mid;
                        F.lastGoal    = F.gate.goal;
                        F.gatesPassed = F.gatesPassed + 1;
                        F.lastGateTime = state.time;    % restart the timeout
                        F.gate        = [];
                        F.state       = "findGate";

                        % Enough gates -> exit the channel
                        if F.gatesPassed >= s.maxGates
                            F = startExit(F, s);
                        end
                    end

                case "exit"
                    % Straight out past the last gate. No final yaw: ends facing
                    % the way it traveled (no time spent aligning)
                    goal = [F.exitGoal(2) F.exitGoal(1) NaN];

                    forExit = ~isempty(nav.waypoint) && ...
                        norm(nav.waypoint - [F.exitGoal(2) F.exitGoal(1)]) < 0.01;
                    if nav.arrived && forExit
                        isComplete = true;
                    end
            end
        end

    end
end


%% ========================================================================
%  LOCAL FUNCTIONS (only FollowThePath's methods can call these)
%  ========================================================================

%% SETTINGS - every tuning number lives here
function s = defineSettings()
s.entranceBackoff  = 1.5; % m
s.buoyClass  = "A0";
s.nearRadius = 5.5;       % m, only buoys this close to the boat are considered.
                          %    Must reach the NEXT pair from where the last midpoint
                          %    was reached, or the boat stops (no goal) in findGate.
s.yawGate    = 30;        % deg, a pair's perpendicular must be within this of the reference
                          %    yaw (previous gate's yaw; boat's yaw for the first gate)
s.tieDist    = 0.5;       % m, pairs whose midpoints are within this of the nearest one
                          %    count as a tie -> the narrowest wins
s.useColors  = true;      % true: a gate must be RED on the left, GREEN on the right
                          %    (colors from ROI_Query). false: colors ignored
s.minGateWidth = 1.5;     % m, buoys closer together than this are not a gate
s.maxGateWidth = 4.0;     % m, buoys farther apart than this are not a gate

% Arrival at a gate is decided by navigation (data.nav: CEP99, yawStd), not here.

% findTask: the entrance gate (uses minGateWidth / maxGateWidth too)
s.entranceRadius   = 12;  % m, both entrance buoys must be this close to the boat
s.entranceDepth    = 7;   % m, depth of the rectangle behind / ahead of the gate
                          %    (about one gate spacing plus margin)
s.entranceMargin   = 1.0; % m, rectangle half-width = gate width / 2 + this
s.entranceHoldTime = 1.0; % s, the same entrance must be found this long -> ready
s.exitDist    = 5.0;      % m, after the last gate: drive this far straight ahead

% Task complete when EITHER happens
s.maxGates    = 15;       % gates reached -> complete
s.gateTimeout = 30;       % s since the last gate was reached (or the task started)
                          %    -> complete (end of channel, or stuck)

end


%% SETUP
function F = initFollowPath(s)
F.settings    = s;
F.state       = "findGate";   % start state
F.gate        = [];
F.gatesPassed = 0;
F.usedIds     = zeros(1, 0);   % track ids of buoys already gone through
F.lastGateYaw = NaN;           % rad, yaw of the last gate reached (NaN = none yet)
F.lastGateMid = [];            % [E N], midpoint of the last gate reached ([] = none yet)
F.lastGateTime = NaN;          % s, when the last gate was reached (NaN = timeout off)
F.entranceIds   = [];          % findTask: ids of the entrance being timed
F.entranceSince = NaN;         % findTask: when that entrance was first found
F.lastGoal     = [];          % [E N], last drive-to point reached ([] = none yet)
F.exitGoal    = [];            % [E N] exit point (set when the channel is done)
end

%% EXIT - point exitDist past the last gate, along the last gate's yaw
function F = startExit(F, s)
fwd            = [sin(F.lastGateYaw) cos(F.lastGateYaw)];   % [E N]
F.exitGoal     = F.lastGateMid + fwd * s.exitDist;
F.lastGateTime = NaN;          % timeout off: the exit leg is the last step
F.gate         = [];
F.state        = "exit";
end

%% BUOYS - every confirmed object of the gate class, with its color
function [buoyEN, buoyId, buoyColor] = allBuoys(objects, s)
buoyEN    = zeros(0, 2);
buoyId    = zeros(0, 1);
buoyColor = strings(0, 1);
if isempty(objects)
    return
end

isBuoy = [objects.className] == s.buoyClass;
if ~any(isBuoy)
    return
end
buoyEN = vertcat(objects(isBuoy).center);        % [E N]
buoyId = [objects(isBuoy).id]';                  % Classify track ids

% Colors from ROI_Query ("red" / "green" / "unknown"); all "unknown" if
% ROI_Query hasn't added the field
if isfield(objects, 'color')
    buoyColor = [objects(isBuoy).color]';
else
    buoyColor = repmat("unknown", numel(buoyId), 1);
end
end


%% NEARBY - the gate-class buoys within nearRadius of the boat
function [nearEN, nearId, nearColor] = nearbyBuoys(objects, boatEN, s)
[buoyEN, buoyId, buoyColor] = allBuoys(objects, s);
near      = hypot(buoyEN(:, 1) - boatEN(1), buoyEN(:, 2) - boatEN(2)) <= s.nearRadius;
nearEN    = buoyEN(near, :);
nearId    = buoyId(near);
nearColor = buoyColor(near);
end


%% ENTRANCE - the red/green pair with an empty side behind it (findTask)
function entrance = findEntrance(EN, ids, colors, boatEN, s)
% Every red + green pair near the boat, a gate width apart. Its direction
% comes from the colors: red on the left, green on the right. It is the
% entrance if the rectangle BEHIND it has no A0 and the rectangle AHEAD has
% at least one. If several qualify, the one nearest the boat wins.
entrance = [];
bestDist = inf;

for r = find(colors == "red")'
    for g = find(colors == "green")'
        % Both buoys near the boat
        if norm(EN(r, :) - boatEN) > s.entranceRadius || ...
           norm(EN(g, :) - boatEN) > s.entranceRadius
            continue
        end

        % Gate width check
        across = EN(g, :) - EN(r, :);              % red -> green = left -> right
        width  = norm(across);
        if width < s.minGateWidth || width > s.maxGateWidth
            continue
        end
        across = across / width;
        fwd    = [-across(2) across(1)];           % forward through the gate
        mid    = 0.5 * (EN(r, :) + EN(g, :));

        % Every OTHER A0, in gate coordinates (along = forward, side = right)
        others = true(numel(ids), 1);
        others([r g]) = false;
        rel    = EN(others, :) - mid;
        along  = rel * fwd';
        side   = rel * across';
        inBand = abs(side) <= width / 2 + s.entranceMargin;

        % Rectangles behind and ahead of the gate
        anyBehind = any(inBand & along < 0 & along >= -s.entranceDepth);
        anyAhead  = any(inBand & along > 0 & along <=  s.entranceDepth);
        if anyBehind || ~anyAhead
            continue                               % not the entrance
        end

        % Entrance candidate: keep the one nearest the boat
        d = norm(mid - boatEN);
        if d < bestDist
            bestDist       = d;
            entrance.ids   = [ids(r) ids(g)];
            entrance.left  = EN(r, :);              % red
            entrance.right = EN(g, :);              % green
            entrance.mid   = mid;
            entrance.width = width;
            entrance.yaw   = atan2(fwd(1), fwd(2));  % rad, NED (0 = North, + = CW)
        end
    end
end
end


%% GATE SELECTION
function gate = findGate(nearEN, nearId, nearColor, refYaw, refEN, s)
% Every pair of nearby buoys: keep it if it is between minGateWidth and
% maxGateWidth wide AND its perpendicular is within yawGate of refYaw
% (previous gate's yaw, or the boat's yaw for the first gate).
% Of those, the NEAREST gate wins: smallest distance from refEN (previous
% gate's midpoint, or the boat for the first gate) to the pair's midpoint.
% Pairs within tieDist of the nearest count as a tie -> the narrowest wins.
% With s.useColors: a pair must also be RED on the left and GREEN on the right
% (looking through the gate along its yaw); gate.left is then the red buoy.
gate = [];

nBuoys = size(nearEN, 1);
if nBuoys < 2
    return
end

yawGate = deg2rad(s.yawGate);
pass    = zeros(0, 5);   % pairs that pass: [leftIdx rightIdx sep midDist gateYaw]

for i = 1:nBuoys-1
    for j = i+1:nBuoys
        lineVec = nearEN(j, :) - nearEN(i, :);
        sep     = hypot(lineVec(1), lineVec(2));

        % Width check: too narrow or too wide to be a gate -> skip this pair
        if sep < s.minGateWidth || sep > s.maxGateWidth
            continue
        end

        perpYaw = wrapToPi(atan2(lineVec(1), lineVec(2)) - pi/2);
        yawErr  = abs(wrapToPi(perpYaw - refYaw));
        yawErr  = min(yawErr, pi - yawErr);   % either perpendicular direction counts

        if yawErr <= yawGate
            % Distance from the reference point to this pair's midpoint
            mid     = 0.5 * (nearEN(i, :) + nearEN(j, :));
            midDist = hypot(mid(1) - refEN(1), mid(2) - refEN(2));

            % Gate yaw: the perpendicular that points along refYaw
            % (forward through the channel, not back the way it came)
            gateYaw = perpYaw;
            if abs(wrapToPi(perpYaw - refYaw)) > pi/2
                gateYaw = wrapToPi(perpYaw + pi);
            end

            % Which buoy is on the left / right going through the gate
            [leftIdx, rightIdx] = leftRight(i, j, nearEN, mid, gateYaw);

            % Color check: red on the left, green on the right
            if s.useColors && ~(nearColor(leftIdx) == "red" && nearColor(rightIdx) == "green")
                continue
            end

            pass(end+1, :) = [leftIdx rightIdx sep midDist gateYaw]; %#ok<AGROW>
        end
    end
end

if isempty(pass)
    return
end

% Nearest gate wins; near-ties go to the narrowest
ties   = pass(pass(:, 4) <= min(pass(:, 4)) + s.tieDist, :);
[~, k] = min(ties(:, 3));
b      = ties(k, :);

gate.ids   = [nearId(b(1)) nearId(b(2))];   % so they can be marked used
gate.left  = nearEN(b(1), :);                % red buoy (when useColors is on)
gate.right = nearEN(b(2), :);                % green buoy (when useColors is on)
gate.mid   = 0.5 * (gate.left + gate.right);
gate.width = b(3);
gate.yaw   = b(5);                          % rad, NED (0 = North, + = CW)
gate.goal  = gate.mid;                      % point to drive to (the entrance's is moved back)
end


%% LEFT / RIGHT - which buoy of a pair is on the left going through the gate
function [leftIdx, rightIdx] = leftRight(i, j, nearEN, mid, gateYaw)
% Looking along gateYaw (the way the boat goes through), the buoy on the
% starboard side is "right", the other one is "left".
starboard = [cos(gateYaw) -sin(gateYaw)];     % right of gateYaw, in [E N]
if (nearEN(i, :) - mid) * starboard' > 0
    leftIdx  = j;
    rightIdx = i;
else
    leftIdx  = i;
    rightIdx = j;
end
end
