classdef StartGate
%STARTGATE  Entry gate (RoboBoat "Navigation Channel"): pass through two gates
%   of tall red/green buoys (GateBuoy class) at the start of the run.
%
%   Called by the task manager in Autonomy.m (current call lines, unchanged):
%     isReady = StartGate.findTask(state, objects);
%     [data.goal, isComplete, data.StartGate] = ...
%         StartGate.autonomy(state, objects, data.StartGate);
%   (init block: data.StartGate = [];)
%
%   findTask - is the task ready to start? Ready when there is a GATE in
%              front of the boat: two confirmed GateBuoys that are
%                - within frontRange of the boat
%                - within +/- frontAngle of the boat's heading
%                - between minGateWidth and maxGateWidth apart
%                - roughly across the boat's heading (the line between them
%                  is within yawGate of perpendicular to the heading)
%              No memory needed: Classify already waits ~2.5 s before it
%              confirms a track, so a pair that shows up here is stable.
%
%   autonomy - one step of the gate cycle: findGate -> navigate -> findGate ...
%     Inputs
%       state   - vehicle state (uses state.time, state.Pos, state.rot(3) for yaw)
%       objects - confirmed objects from Classify (uses id, className, center [E N])
%                 and ROI_Query (uses color only if s.useColors is true)
%       memory  - task memory. [] the first time, then whatever autonomy
%                 returned last time.
%     Outputs
%       goal       - [N E yaw] goal for waypointControl: passDist past the gate
%                    midpoint, facing straight through the gate. [] = no goal.
%       isComplete - true when the task is done: gatesToPass gates passed, OR
%                    timeout seconds since the task started.
%       memory     - updated task memory. Useful fields:
%                      memory.state       "findGate" / "navigate"
%                      memory.gate        current gate (ids, left, right, mid [E N], width, yaw) or []
%                      memory.gatesPassed number of gates passed
%                      memory.usedIds     track ids of buoys already gone through
%                      memory.startTime   s, when the task started (for the timeout)
%
%   States (cycle: findGate -> navigate -> findGate -> ...)
%     findGate - (start state) pick the gate: the pair of UNUSED GateBuoys
%                in front of the boat (same tests as findTask) whose midpoint
%                is closest to the boat. Reference heading = the boat's yaw for
%                the first gate, the last gate's yaw after that (the boat may
%                still be turning when it looks for gate 2).
%                Found -> navigate. None -> first gate: no goal; later gates:
%                creep creepDist ahead of the last gate along its yaw (gate 2
%                can be 25-100 ft away, past where the LiDAR confirms buoys).
%     navigate - drive to passDist past the gate midpoint, facing through it.
%                Buoy positions are refreshed from their tracks every frame.
%                Boat is passedAlong past the gate line -> gate passed, both
%                buoys marked used -> findGate (or complete after gatesToPass).
%
%   NOTE: settings are read once on the first autonomy call. Restart the sim
%   after editing them.

    methods (Static)

        function isReady = findTask(state, objects)
    
            % === Ready when there are 2 tall buoys ===
            % s = defineSettings();
            % boatEN = [state.Pos(2) state.Pos(1)];   % [E N]
            % yaw    = state.rot(3);
            % 
            % [EN, ids, colors] = gateBuoys(objects, s);
            % gate = findGate(EN, ids, colors, boatEN, yaw, zeros(1, 0), s);
            % isReady = ~isempty(gate);

            % === Bypass to start it instantly ===
            isReady = true;
        end

        function [goal, isComplete, M] = autonomy(state, objects, M)
            % ---- First call: set up memory ----
            if isempty(M)
                M = initStartGate(defineSettings(), state.time);
                fprintf("StartGate: started at t = %.1f s\n", state.time);
            end
            s = M.settings;

            goal       = [];
            isComplete = false;

            boatEN = [state.Pos(2) state.Pos(1)];   % [E N]
            yaw    = state.rot(3);

            % ---- Timeout: checked every frame, since a timeout is exactly the
            %      case where no gate gets passed.
            if state.time - M.startTime > s.timeout
                fprintf("StartGate: TIMEOUT after %.0f s, %d gate(s) passed\n", ...
                        s.timeout, M.gatesPassed);
                isComplete = true;
                return
            end

            [EN, ids, colors] = gateBuoys(objects, s);

            % ---- State machine ----
            switch M.state

                case "findGate"
                    % Reference heading: boat's yaw for the first gate, then the
                    % last gate's yaw (the course is roughly straight ahead)
                    if isnan(M.lastGateYaw)
                        refYaw = yaw;
                    else
                        refYaw = M.lastGateYaw;
                    end

                    gate = findGate(EN, ids, colors, boatEN, refYaw, M.usedIds, s);

                    if ~isempty(gate)
                        M.gate  = gate;
                        M.state = "navigate";
                        fprintf("StartGate: gate %d found, ids [%d %d], width %.2f m\n", ...
                                M.gatesPassed + 1, gate.ids(1), gate.ids(2), gate.width);
                        goal = gateGoal(M.gate, s);
                    elseif ~isempty(M.lastGateMid)
                        % Gate 2 not seen yet: creep ahead along the last gate's yaw
                        % (fixed point, so navigation doesn't reset every frame)
                        fwd   = [sin(M.lastGateYaw) cos(M.lastGateYaw)];   % [E N]
                        creep = M.lastGateMid + s.creepDist * fwd;
                        goal  = [creep(2) creep(1) M.lastGateYaw];
                    end

                case "navigate"
                    % Refresh the buoy positions from their tracks (they get more
                    % accurate as the boat gets closer). A lost track keeps its
                    % last position.
                    M.gate = refreshGate(M.gate, EN, ids, M.gate.yaw);
                    goal   = gateGoal(M.gate, s);

                    % Passed: the boat is passedAlong past the line between the buoys
                    fwd   = [sin(M.gate.yaw) cos(M.gate.yaw)];   % [E N]
                    along = (boatEN - M.gate.mid) * fwd';
                    if along >= s.passedAlong
                        M.gatesPassed = M.gatesPassed + 1;
                        M.usedIds     = [M.usedIds M.gate.ids];
                        M.lastGateYaw = M.gate.yaw;
                        M.lastGateMid = M.gate.mid;
                        M.gate        = [];
                        M.state       = "findGate";
                        fprintf("StartGate: gate %d passed at t = %.1f s\n", ...
                                M.gatesPassed, state.time);

                        if M.gatesPassed >= s.gatesToPass
                            fprintf("StartGate: complete\n");
                            isComplete = true;
                        end
                    end
            end
        end

    end
end


%% ========================================================================
%  LOCAL FUNCTIONS (only StartGate's methods can call these)
%  ========================================================================

%% SETTINGS - every tuning number lives here
function s = defineSettings()

% Which buoys make a gate
s.buoyClass    = "GateBuoy";  % tall buoys (Classify.m)
s.useColors    = false;   % true: a gate must be RED on the left, GREEN on the right
                          %    (ROI_Query). Off by default: color isn't reliable yet.
s.minGateWidth = 1.5;     % m, gates are 6-10 ft = 1.83-3.05 m, plus margin
s.maxGateWidth = 4.0;     % m

% "In front of the boat" (findTask and findGate)
s.frontRange = 15;        % m, buoys farther than this are ignored (Classify's maxRange)
s.frontAngle = 45;        % deg, buoys must be within +/- this of the reference heading
s.yawGate    = 45;        % deg, the gate's perpendicular must be within this of the
                          %    reference heading (2nd gate is NOT aligned with the 1st)

% Driving through
s.passDist    = 2.0;      % m, waypoint is this far PAST the gate midpoint, so the
                          %    whole boat clears the gate (0 = exactly on the midpoint)
s.passedAlong = 0.5;      % m, boat center this far past the gate line = gate passed
                          %    (must be < passDist, or the boat stops before counting)
s.creepDist   = 3.0;      % m, if gate 2 isn't seen yet, drive this far past gate 1

% Task complete when EITHER happens
s.gatesToPass = 2;        % gates passed -> complete
s.timeout     = 30;       % s of sim time since the task started -> complete

end


%% SETUP
function M = initStartGate(s, t)
M.settings    = s;
M.state       = "findGate";    % start state
M.gate        = [];
M.gatesPassed = 0;
M.usedIds     = zeros(1, 0);   % track ids of buoys already gone through
M.lastGateYaw = NaN;           % rad, yaw of the last gate passed (NaN = none yet)
M.lastGateMid = [];            % [E N], midpoint of the last gate passed ([] = none yet)
M.startTime   = t;             % s, timeout clock starts with the task
end


%% BUOYS - every confirmed tall buoy, with its color
function [EN, ids, colors] = gateBuoys(objects, s)
EN     = zeros(0, 2);
ids    = zeros(0, 1);
colors = strings(0, 1);
if isempty(objects)
    return
end

isBuoy = [objects.className] == s.buoyClass;
if ~any(isBuoy)
    return
end
EN  = vertcat(objects(isBuoy).center);   % [E N]
ids = [objects(isBuoy).id]';

if isfield(objects, 'color')
    colors = [objects(isBuoy).color]';
else
    colors = repmat("unknown", numel(ids), 1);
end
end


%% GATE SELECTION - closest pair of unused tall buoys in front of the boat
function gate = findGate(EN, ids, colors, boatEN, refYaw, usedIds, s)
gate = [];

% Unused buoys in front: close enough and within frontAngle of refYaw
rel     = EN - boatEN;
dist    = hypot(rel(:, 1), rel(:, 2));
bearing = atan2(rel(:, 1), rel(:, 2));                 % rad, NED (0 = North, + = CW)
inFront = dist <= s.frontRange & ...
          abs(wrapToPi(bearing - refYaw)) <= deg2rad(s.frontAngle) & ...
          ~ismember(ids, usedIds);
EN     = EN(inFront, :);
ids    = ids(inFront);
colors = colors(inFront);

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

        % Gate yaw: perpendicular to the buoy line, pointing along refYaw
        perpYaw = wrapToPi(atan2(lineVec(1), lineVec(2)) - pi/2);
        if abs(wrapToPi(perpYaw - refYaw)) > pi/2
            perpYaw = wrapToPi(perpYaw + pi);
        end
        if abs(wrapToPi(perpYaw - refYaw)) > deg2rad(s.yawGate)
            continue                                  % line not across the heading
        end

        mid = 0.5 * (EN(i, :) + EN(j, :));
        [l, r] = leftRight(i, j, EN, mid, perpYaw);
        if s.useColors && ~(colors(l) == "red" && colors(r) == "green")
            continue
        end

        % Closest midpoint to the boat wins
        d = norm(mid - boatEN);
        if d < bestDist
            bestDist   = d;
            gate.ids   = [ids(l) ids(r)];
            gate.left  = EN(l, :);
            gate.right = EN(r, :);
            gate.mid   = mid;
            gate.width = width;
            gate.yaw   = perpYaw;                     % rad, NED
        end
    end
end
end


%% REFRESH - update a locked gate's buoy positions from their tracks
function gate = refreshGate(gate, EN, ids, refYaw)
k = find(ids == gate.ids(1), 1);
if ~isempty(k), gate.left = EN(k, :); end
k = find(ids == gate.ids(2), 1);
if ~isempty(k), gate.right = EN(k, :); end

lineVec    = gate.right - gate.left;
gate.mid   = 0.5 * (gate.left + gate.right);
gate.width = hypot(lineVec(1), lineVec(2));

% Recompute the yaw, keeping the same direction through the gate
yaw = wrapToPi(atan2(lineVec(1), lineVec(2)) - pi/2);
if abs(wrapToPi(yaw - refYaw)) > pi/2
    yaw = wrapToPi(yaw + pi);
end
gate.yaw = yaw;
end


%% GOAL - passDist past the gate midpoint, facing through it
function goal = gateGoal(gate, s)
fwd  = [sin(gate.yaw) cos(gate.yaw)];        % [E N]
wp   = gate.mid + s.passDist * fwd;          % [E N]
goal = [wp(2) wp(1) gate.yaw];               % [N E yaw]
end


%% LEFT / RIGHT - which buoy of a pair is on the left going through the gate
function [leftIdx, rightIdx] = leftRight(i, j, EN, mid, gateYaw)
starboard = [cos(gateYaw) -sin(gateYaw)];   % right of gateYaw, in [E N]
if (EN(i, :) - mid) * starboard' > 0
    leftIdx  = j;
    rightIdx = i;
else
    leftIdx  = i;
    rightIdx = j;
end
end
