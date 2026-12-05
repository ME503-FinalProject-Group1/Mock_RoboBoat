classdef ScanTheCode
%SCANTHECODE  Drive to the light tower, watch it, report the color sequence.
%
%   Called by the task manager in Autonomy.m:
%     [isReady, data.ScanTheCode] = ScanTheCode.findTask(state, objects, data.ScanTheCode);
%     [data.goal, isComplete, scanthecode, data.ScanTheCode] = ...
%         ScanTheCode.autonomy(state, objects, data.nav, cameraImage, data.ScanTheCode);
%   (init block: data.ScanTheCode = [];)
%
%   findTask - ready when Classify has a confirmed light tower. Its position
%              and the viewing point are kept in memory, so autonomy knows
%              where to go even if the task starts later.
%
%   autonomy - states:
%     approach - drive to the viewing point (viewDist from the tower, on the
%                side the boat came from), facing the tower.
%                Navigation "arrived" there -> observe.
%     observe  - hold the viewing point and watch the tower. Each frame:
%                ROI = the panel rectangle (panelBottom..panelTop above the
%                water, panelWidth wide) at the tower's centroid, projected
%                with ROI_Query.worldBox; panel color from
%                ROI_Query.classifyTowerColor.
%                Sequence: a color counts after minColorFrames in a row
%                (never the same color twice in a row, at most 3 colors);
%                minBlackFrames of black end a sequence (kept only if exactly
%                3 colors that started right after a black). Done
%                when the same sequence is seen requiredRepeats times, or at
%                observeTimeout (most-seen sequence if guessOnTimeout).
%
%     Outputs
%       goal        - [N E yaw] for waypointControl
%       isComplete  - true when the task is done
%       scanthecode - the color sequence (e.g. 'RGB'), or '' until it is known.
%                     NOTE: the sim only accepts the FIRST value assigned, so
%                     this stays '' until the sequence is certain.
%       memory      - task memory (data.ScanTheCode)
%
%   NOTE: settings are read once on the first call. Restart the sim after
%   editing them.

    methods (Static)

        function [isReady, F] = findTask(state, objects, F)
            % ---- First call: set up memory ----
            if isempty(F)
                F = initScanTheCode(defineSettings());
            end
            s = F.settings;
            isReady = false;

            % Any confirmed light tower?
            [towerEN, towerId, towerObj] = findTower(objects, s);
            if isempty(towerEN)
                return
            end

            % Ready: remember the tower and where to watch it from.
            % Viewing point = viewDist from the tower, toward the boat.
            boatEN = [state.Pos(2) state.Pos(1)];
            toBoat = (boatEN - towerEN) / max(norm(boatEN - towerEN), eps);

            F.towerId  = towerId;
            F.towerEN  = towerEN;
            F.towerObj = towerObj;     % center / area / height, for the image projection
            F.viewEN  = towerEN + toBoat * s.viewDist;
            F.viewYaw = atan2(-toBoat(1), -toBoat(2));   % facing the tower
            F.state   = "approach";
            isReady   = true;
        end


        function [goal, isComplete, scanthecode, F] = autonomy(state, objects, nav, cameraImage, F)
            % ---- First call without findTask (e.g. testing): set up memory ----
            if isempty(F)
                F = initScanTheCode(defineSettings());
            end
            s = F.settings;

            isComplete  = false;
            scanthecode = '';

            % No tower known yet (findTask didn't run): nothing to do
            if isempty(F.viewEN)
                goal = [];
                return
            end

            % Goal is always the viewing point, facing the tower
            goal = [F.viewEN(2) F.viewEN(1) F.viewYaw];

            % ---- State machine ----
            switch F.state

                case "approach"
                    % Arrived at the viewing point (nav is from last frame, so
                    % check the arrival is for THIS goal) -> start watching
                    forThisGoal = ~isempty(nav.waypoint) && ...
                                  norm(nav.waypoint - [F.viewEN(2) F.viewEN(1)]) < 0.01;
                    if nav.arrived && forThisGoal
                        F.observeStart = state.time;
                        F.state        = "observe";
                    end

                case "observe"
                    % Where to look: the panel rectangle (fixed size, in meters)
                    % standing at the tower's centroid, projected into the image
                    F.towerObj = latestTower(objects, F.towerId, F.towerObj);
                    panelBox   = ROI_Query.worldBox(state, F.towerObj.center, ...
                                   s.panelBottom, s.panelTop, s.panelWidth, cameraImage);
                    F.roiRect  = padBox(panelBox, s.roiPad);

                    % Panel color this frame
                    % Panel color this frame: direct sample of the panel's middle,
                    % or the Sobel / blob search inside the padded ROI
                    if s.directSample
                        [color, bbox] = ROI_Query.towerColorDirect(cameraImage, panelBox);
                    else
                        [color, bbox, F.towerROI] = ROI_Query.classifyTowerColor(cameraImage, F.towerROI, F.roiRect);
                    end
                    F.towerBox   = bbox;
                    F.towerColor = color;

                    % Add this frame's color to the sequence
                    [F, done] = updateSequence(F, F.towerColor, s);

                    if done
                        % Same 3-color sequence seen requiredRepeats times
                        scanthecode = F.code;
                        isComplete  = true;
                    elseif state.time - F.observeStart > s.observeTimeout
                        % Out of time: report the most-seen sequence (if allowed / any)
                        if s.guessOnTimeout && ~isempty(F.seqSeen)
                            F.code      = mostSeen(F.seqSeen);
                            scanthecode = F.code;
                            if s.verbose
                                fprintf("ScanTheCode: timeout, reporting %s\n", F.code);
                            end
                        end
                        isComplete = true;
                    end
                    % Task finished: clear the plot boxes (autonomy won't run again)
                    if isComplete
                        F.roiRect  = [];
                        F.towerBox = [];
                    end
            end
        end

    end
end


%% ========================================================================
%  LOCAL FUNCTIONS (only ScanTheCode's methods can call these)
%  ========================================================================

%% SETTINGS - every tuning number lives here
function s = defineSettings()

s.towerClass     = "LightTower";   % Classify class of the light tower
s.viewDist       = 4.5;    % m, viewing point distance from the tower center
                           %    (keep outside the tower's inflated hull)
s.observeTimeout = 30;     % s watching with no full sequence -> complete

% Sequence recognition (3 colors from R/G/B, no color twice in a row,
% black = off period between sequences)
s.minColorFrames  = 2;     % frames in a row a color must be seen to count
s.minBlackFrames  = 1;     % frames in a row of black (off) that end a sequence
s.requiredRepeats = 2;     % the same sequence must be seen this many times
s.guessOnTimeout  = true;  % at the timeout, report the most-seen sequence (if any)
s.verbose         = true;  % print colors / sequences in the command window

% The light panel, as an upright rectangle at the tower's centroid (meters).
% Fixed sizes, so the ROI doesn't depend on LiDAR height/area. Keep the post
% OUT of it (the tallest blob wins) -> panelBottom at the panel's lower edge.
s.panelBottom = 1.4;       % m above the water, panel lower edge
s.panelTop    = 2.2;       % m above the water, panel upper edge
s.panelWidth  = 1.2;       % m, panel width
s.roiPad      = 0.25;      % pad the ROI by this fraction on each side, so the
                           %    panel doesn't touch the edge (imclearborder)
s.directSample = true;     % true: sample the panel's middle directly (fast)
                           % false: Sobel / blob search (classifyTowerColor)
end


%% SETUP
function F = initScanTheCode(s)
F.settings     = s;
F.state        = "approach";
F.towerId      = [];
F.towerEN      = [];          % [E N] tower center
F.viewEN       = [];          % [E N] viewing point
F.viewYaw      = NaN;         % rad, yaw at the viewing point (facing the tower)
F.observeStart = NaN;         % s, when watching started
F.code         = '';          % the color sequence, once known
F.towerObj     = [];          % tower object (center, area, height) for projection
F.towerROI     = [];          % ROI_Query.classifyTowerColor memory (box smoothing)
F.roiRect      = [];          % [x y w h] ROI searched this frame (for the plot)
F.towerBox     = [];          % [x y w h] detected panel box (for the plot)
F.towerColor   = "";          % latest panel color (for the plot)
F.runColor     = "";          % color of the current run of frames
F.runCount     = 0;           % frames in the current run
F.runUsed      = false;       % true once the current run has been counted
F.seq          = '';          % sequence being built, e.g. 'RG'
F.seqSeen      = strings(0, 1);   % complete 3-color sequences seen so far
F.seqAfterBlack = false;      % true once a black has been seen (sequence start is known)
end


%% TOWER - the first confirmed light tower (if any)
function [towerEN, towerId, towerObj] = findTower(objects, s)
towerEN  = [];
towerId  = [];
towerObj = [];
if isempty(objects)
    return
end
isTower = find([objects.className] == s.towerClass);
if isempty(isTower)
    return
end
towerObj = objects(isTower(1));
towerEN  = towerObj.center;              % [E N]
towerId  = towerObj.id;
end


%% LATEST TOWER - this frame's tower object if its track is still there,
%  otherwise the one remembered (the tower doesn't move)
function towerObj = latestTower(objects, towerId, towerObj)
if isempty(objects)
    return
end
k = find([objects.id] == towerId, 1);
if ~isempty(k)
    towerObj = objects(k);
end
end


%% PAD - grow a box [x y w h] by pad (fraction) on every side ([] stays [])
function box = padBox(box, pad)
if isempty(box)
    return
end
box = [box(1) - pad * box(3), box(2) - pad * box(4), ...
       box(3) * (1 + 2 * pad),  box(4) * (1 + 2 * pad)];
end


%% SEQUENCE - add one frame's panel color to the sequence
function [F, done] = updateSequence(F, color, s)
% color: "Red" / "Green" / "Blue" / "Black", or "" (no panel found)
% done : true when the same 3-color sequence has been seen requiredRepeats times
done = false;
if color == ""
    return                                  % no panel this frame: skip it
end

% Count frames in a row of the same color
if color == F.runColor
    F.runCount = F.runCount + 1;
else
    F.runColor = color;
    F.runCount = 1;
    F.runUsed  = false;
end

% Only act once per run, when it is long enough
if color == "Black"
    needed = s.minBlackFrames;
else
    needed = s.minColorFrames;
end
if F.runUsed || F.runCount < needed
    return
end
F.runUsed = true;

if color == "Black"
    % Off period: end of a sequence. Keep it only if it has exactly 3 colors
    % AND it started right after a black (so it's not a rotated piece from
    % when watching started mid-sequence)
    if numel(F.seq) == 3 && F.seqAfterBlack
        F.seqSeen(end+1, 1) = string(F.seq);
        timesSeen = sum(F.seqSeen == string(F.seq));
        if s.verbose
            fprintf("ScanTheCode: sequence %s (seen %d of %d)\n", F.seq, timesSeen, s.requiredRepeats);
        end
        if timesSeen >= s.requiredRepeats
            F.code = F.seq;
            done   = true;
        end
    elseif s.verbose && ~isempty(F.seq)
        fprintf("ScanTheCode: dropped sequence %s (not a full one after a black)\n", F.seq);
    end
    F.seq = '';
    F.seqAfterBlack = true;                 % the next sequence starts after a black
else
    % A color: add its letter, unless it's the same as the last one, or the
    % sequence already has 3 (then wait for the black that ends it)
    name   = char(color);
    letter = name(1);                       % "Red" -> 'R'
    if numel(F.seq) >= 3
        if s.verbose && F.seq(end) ~= letter
            fprintf("ScanTheCode: %s ignored, %s is full (waiting for black)\n", letter, F.seq);
        end
    elseif isempty(F.seq) || F.seq(end) ~= letter
        F.seq(end+1) = letter;
        if s.verbose
            fprintf("ScanTheCode: color %s -> %s\n", letter, F.seq);
        end
    end
end
end


%% MOST SEEN - the sequence seen the most times
function code = mostSeen(seqSeen)
[names, ~, k] = unique(seqSeen);
[~, best]     = max(accumarray(k, 1));
code = char(names(best));
end
