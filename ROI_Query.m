classdef ROI_Query
%ROI_QUERY  All camera / color questions go through here.
%
%   Objects come from Classify.m (LiDAR), which already knows where each one
%   is (center [E N]), how big it is (area) and how tall (height). ROI_Query
%   projects an object into the camera image to get its box (the ROI), and
%   looks at the color inside that box.
%
%   Calls from Autonomy.m:
%     % init block:  data.roi = [];
%     % every frame, right after Classify (ONE call colors every listed class):
%     [objects, data.roi] = ROI_Query.classifyColors(cameraImage, state, objects, data.roi);
%     % tasks then just read objects(i).color
%   Scan the Code (from ScanTheCode.m):
%     rect = ROI_Query.worldBox(state, centerEN, bottomH, topH, widthM, cameraImage);
%     [colorName, bbox, mem] = ROI_Query.classifyTowerColor(cameraImage, mem, rect);
%   Any object's box (waterline up to its LiDAR height):
%     rect = ROI_Query.objectBox(state, obj, cameraImage);
%
%   Camera (from the earlier assignment): 120 deg horizontal field of view,
%   square pixels, at [0.27 0 0] m in the boat FRD frame, looking straight
%   forward with no tilt.

    methods (Static)

        function [objects, memory] = classifyColors(cameraImage, state, objects, memory)
            % Gives every object a .color field:
            %   classes listed in s.classColors: one of that class's colors
            %   (e.g. A0: "red"/"green"), or "unknown" (not enough votes yet)
            %   all other objects: ""
            % Each frame, every listed object that is clearly in view gets ONE
            % vote from the color inside its box. The color is remembered per
            % Classify track id, so it sticks to the object out of view too.
            %
            % memory (data.roi) holds:
            %   settings     - tuning numbers (see defineSettings below)
            %   ids, votes   - track id and its vote count for each color in
            %                  s.colors (one column per color)
            %   boxes        - this frame's boxes [x y w h] (for the plot)
            %   boxColor     - color shown for each box (for the plot)

            % ---- First call: set up memory ----
            if isempty(memory) || ~isfield(memory, 'settings')
                memory.settings = defineSettings();
                memory.ids      = zeros(0, 1);
                memory.votes    = zeros(0, numel(memory.settings.colors));   % one column per color
            end
            s = memory.settings;
            memory.boxes    = zeros(0, 4);
            memory.boxColor = strings(0, 1);

            if isempty(objects)
                return
            end

            % ---- Vote (only when there is a picture) ----
            if ~isempty(cameraImage)
                imgH = size(cameraImage, 1);
                imgW = size(cameraImage, 2);

                % Where is every object in the image? (all classes, so a
                % nearer object of any kind can block a buoy behind it)
                P = cell(numel(objects), 1);
                for i = 1:numel(objects)
                    P{i} = projectObject(objects(i), state, imgW, imgH, s);
                end

                for i = 1:numel(objects)
                    allowed = allowedColors(objects(i).className, s);   % [] = not colored
                    if isempty(allowed) || ~P{i}.inView
                        continue
                    end

                    % Skip the object if a nearer object covers the same columns
                    if s.useBlocking && isBlocked(i, P)
                        continue
                    end

                    % One vote from the color inside the box (only this class's colors)
                    c = sampleColor(cameraImage, P{i}.rect, allowed, s);   % 0 = none
                    [memory, k] = findOrAddId(memory, objects(i).id, numel(s.colors));
                    if c > 0
                        memory.votes(k, c) = memory.votes(k, c) + 1;
                    end

                    % Remember the box for the plot
                    memory.boxes(end+1, :) = P{i}.rect;
                    memory.boxColor(end+1, 1) = decideColor(memory.votes(k, :), allowed, s);
                end
            end

            % ---- Hand the remembered color to every object ----
            for i = 1:numel(objects)
                allowed = allowedColors(objects(i).className, s);
                k = find(memory.ids == objects(i).id, 1);
                if isempty(allowed)
                    objects(i).color = "";                 % class doesn't get a color
                elseif isempty(k)
                    objects(i).color = "unknown";          % never voted yet
                else
                    objects(i).color = decideColor(memory.votes(k, :), allowed, s);
                end
            end
        end

        function [colorName, bbox] = towerColorDirect(cameraImage, panelRect)
            % Light panel color by sampling the MIDDLE of the projected panel
            % rectangle directly (no edge / blob search). Same color rule as
            % classifyTowerColor: mean RGB -> "Black" if the brightest channel
            % is under towerBlackThresh, otherwise the strongest channel.
            %   panelRect - [x y w h] panel rectangle from worldBox (NOT padded)
            %   colorName - "Red" / "Green" / "Blue" / "Black", or "" if not in view
            %   bbox      - the area actually sampled [x y w h] (for the plot), or []
            colorName = "";
            bbox      = [];
            if isempty(cameraImage) || isempty(panelRect)
                return
            end
            s    = defineSettings();
            imgH = size(cameraImage, 1);
            imgW = size(cameraImage, 2);

            % Middle part of the panel only (keeps the frame and sky out)
            cxP = panelRect(1) + panelRect(3) / 2;
            cyP = panelRect(2) + panelRect(4) / 2;
            w   = panelRect(3) * s.towerSampleShrink;
            h   = panelRect(4) * s.towerSampleShrink;
            x1 = max(1,    round(cxP - w / 2));
            x2 = min(imgW, round(cxP + w / 2));
            y1 = max(1,    round(cyP - h / 2));
            y2 = min(imgH, round(cyP + h / 2));
            if x2 < x1 || y2 < y1
                return
            end
            bbox = [x1 y1 x2 - x1 y2 - y1];

            % Mean color of the sampled pixels
            pix     = im2double(cameraImage(y1:y2, x1:x2, :));
            meanRGB = squeeze(mean(mean(pix, 1), 2)).';

            if max(meanRGB) < s.towerBlackThresh
                colorName = "Black";
            else
                [~, colorIdx] = max(meanRGB);
                names     = ["Red" "Green" "Blue"];
                colorName = names(colorIdx);
            end
        end

        function [colorName, bbox, memory] = classifyTowerColor(cameraImage, memory, roiRect)
            % Light tower panel color, for Scan the Code (moved here from the
            % earlier assignment; same steps). ROI -> grayscale -> Sobel
            % edges -> clean up -> fill -> tallest blob = panel -> mean RGB.
            %   roiRect   - [x y w h] area to search (the panel rectangle projected
            %               by worldBox). [] = not in view -> no color. Must not
            %               include the post (the tallest blob wins).
            %   colorName - "Red" / "Green" / "Blue" / "Black", or "" if no panel
            %   bbox      - panel box [x y w h] in the full image, or []
            %   memory    - keeps memory.smoothedBBox (box smoothed over time,
            %               in full-image pixels)
            colorName = "";
            bbox      = [];
            if isempty(cameraImage)
                return
            end
            imgH = size(cameraImage, 1);
            imgW = size(cameraImage, 2);

            % No ROI (tower not in view): nothing to look at
            if nargin < 3 || isempty(roiRect)
                return
            end

            % Keep it on the image (whole pixels), so the offset below is right
            x1 = max(1,    floor(roiRect(1)));
            y1 = max(1,    floor(roiRect(2)));
            x2 = min(imgW, ceil(roiRect(1) + roiRect(3)));
            y2 = min(imgH, ceil(roiRect(2) + roiRect(4)));
            if x2 - x1 < 5 || y2 - y1 < 5
                return                                % too small / off the image
            end
            cameraROI      = [x1 y1 x2 - x1 y2 - y1];
            cameraImageROI = imcrop(cameraImage, cameraROI);

            % Grayscale, then Sobel edges
            grayImage  = rgb2gray(cameraImageROI);
            sobelImage = edge(grayImage, "Sobel", 0.1);

            % Remove specks, close and fill the panel into one blob
            sobelImage = bwareaopen(sobelImage, 30);
            sobelImage = imclose(sobelImage, strel("square", 5));
            sobelImage = imfill(sobelImage, "holes");
            sobelImage = imclearborder(sobelImage);

            stats = regionprops(sobelImage, "BoundingBox");
            if isempty(stats)
                return
            end

            % Panel = blob with the highest height/width ratio (post not in frame)
            aspect = zeros(numel(stats), 1);
            for k = 1:numel(stats)
                bb = stats(k).BoundingBox;
                aspect(k) = bb(4) / bb(3);
            end
            [~, idx] = max(aspect);
            box = stats(idx).BoundingBox;

            % Box in full-image coordinates (the ROI can move frame to frame,
            % so smoothing is done in full-image pixels)
            box(1:2) = box(1:2) + cameraROI(1:2) - 1;

            % Smooth the box over time
            alpha = 0.6;
            if ~isfield(memory, "smoothedBBox") || isempty(memory.smoothedBBox)
                memory.smoothedBBox = box;
            else
                memory.smoothedBBox = alpha * memory.smoothedBBox + (1 - alpha) * box;
            end
            bbox = memory.smoothedBBox;

            % Mean color inside the box (original RGB image)
            x1 = max(1, floor(bbox(1)));
            y1 = max(1, floor(bbox(2)));
            x2 = min(imgW, ceil(bbox(1) + bbox(3) - 1));
            y2 = min(imgH, ceil(bbox(2) + bbox(4) - 1));

            meanRGB = [0 0 0];
            if x2 >= x1 && y2 >= y1
                pix     = im2double(cameraImage(y1:y2, x1:x2, :));
                meanRGB = squeeze(mean(mean(pix, 1), 2)).';
            end

            blackThresh = 0.3;
            if max(meanRGB) < blackThresh
                colorName = "Black";
            else
                [~, colorIdx] = max(meanRGB);
                switch colorIdx
                    case 1
                        colorName = "Red";
                    case 2
                        colorName = "Green";
                    otherwise
                        colorName = "Blue";
                end
            end
        end
        function rect = worldBox(state, centerEN, bottomH, topH, widthM, cameraImage)
            % A rectangle standing upright at centerEN [E N], from bottomH to
            % topH meters above the water, widthM wide, as seen in the camera
            % image: [x y w h] in pixels, or [] if it isn't in view.
            % Used for parts of an object whose size is known (e.g. the light
            % tower panel), so it doesn't depend on LiDAR height or area.
            rect = [];
            if isempty(cameraImage) || isempty(centerEN)
                return
            end
            p = projectBox(centerEN, bottomH, topH, widthM, state, ...
                           size(cameraImage, 2), size(cameraImage, 1), defineSettings());
            if p.inView
                rect = p.rect;
            end
        end


        function rect = objectBox(state, obj, cameraImage)
            % Where a Classify object shows up in the camera image: [x y w h]
            % (from the waterline up to its height), or [] if it isn't in view.
            % obj needs center [E N], area and height (any Classify object).
            rect = [];
            if isempty(cameraImage) || isempty(obj)
                return
            end
            p = projectObject(obj, state, size(cameraImage, 2), size(cameraImage, 1), defineSettings());
            if p.inView
                rect = p.rect;
            end
        end
    end
end


%% ========================================================================
%  LOCAL FUNCTIONS (only ROI_Query's methods can call these)
%  ========================================================================

%% SETTINGS - every tuning number lives here
function s = defineSettings()

% Colors: name and hue range [low high] (hue 0..1). low > high means the
% range wraps around 1 (red sits at both ends of the hue circle).
s.colors   = ["red"        "yellow"     "green"      "blue"];
s.hueRange = [0.95 0.05;   0.10 0.18;   0.20 0.45;   0.55 0.70];

% Which Classify classes get a color, and which colors each one can be.
% (field name = Classify class name; a class not listed here gets "")
s.classColors.A0       = ["red" "green"];
s.classColors.GateBuoy = ["red" "green"];
s.classColors.A2       = ["red" "yellow" "green"];

% Camera (from the earlier assignment)
s.hfov      = 120;          % deg, horizontal field of view
s.camOffset = [0.27 0 -0.4];   % m, camera position in the boat FRD frame [x y z]

% When a buoy is clear enough to judge
s.useBlocking = false;      % true: skip an object hidden behind a nearer one (isBlocked)
s.minRange = 1.0;           % m, closer than this: too close / partly out of frame
s.maxRange = 15;            % m, farther than this: too few pixels
s.minBoxPx = 4;             % px, boxes narrower than this are skipped

% Color inside the box
s.sampleShrink = 0.6;       % use the middle 60% of the box (edges are water/sky)
s.satMin    = 0.35;         % saturation: below this is grey/white/water glare
s.valMin    = 0.20;         % brightness: below this is too dark to judge
s.minFrac   = 0.15;         % this fraction of sampled pixels must be the color

% Light tower panel, direct sampling (towerColorDirect)
s.towerSampleShrink = 0.5;  % sample the middle 60% of the panel rectangle
s.towerBlackThresh  = 0.35;  % brightest channel below this = "Black" (off)

% Votes -> color
s.minVotes  = 5;            % votes needed before a color is given
s.voteShare = 0.7;          % the winning color needs this share of the votes

end


%% PROJECT - where an object shows up in the camera image
function p = projectObject(obj, state, imgW, imgH, s)
% Box from the waterline up to the object's LiDAR height, as wide as its hull
diameter = 2 * sqrt(obj.area / pi);                       % m, from hull area
p = projectBox(obj.center, 0, obj.height, diameter, state, imgW, imgH, s);
end


%% PROJECT BOX - an upright rectangle (in meters) into the camera image
function p = projectBox(centerEN, bottomH, topH, widthM, state, imgW, imgH, s)
% centerEN        - [E N] where the rectangle stands
% bottomH, topH   - m above the water of its bottom and top edges
% widthM          - m wide
% p.inView - true if in front of the camera, in range, in the field of view,
%            big enough, and (at least partly) on the image
% p.dist   - m in front of the camera
% p.rect   - box [x y w h] in pixels (x, y = top-left corner)
p.inView = false;
p.dist   = inf;
p.rect   = [];

% Camera model (square pixels, no tilt)
fx = (imgW / 2) / tand(s.hfov / 2);    % focal length in pixels
fy = fx;
cx = imgW / 2;                          % image center
cy = imgH / 2;

% Position relative to the camera: forward / right (m)
yaw   = state.rot(3);
rel   = centerEN - [state.Pos(2) state.Pos(1)];         % [E N] from the boat
fwd   = rel * [sin(yaw); cos(yaw)]  - s.camOffset(1);   % ahead of the camera
right = rel * [cos(yaw); -sin(yaw)] - s.camOffset(2);   % right of the camera
p.dist = fwd;

% In range and inside the field of view?
if fwd < s.minRange || fwd > s.maxRange
    return
end
if abs(right / fwd) > tand(s.hfov / 2)
    return
end

% Rows of the top and bottom edges (up = -z), column of the center
u    = cx + fx * right / fwd;
wPx  = fx * widthM / fwd;
vTop = cy + fy * (-topH    - s.camOffset(3)) / fwd;
vBot = cy + fy * (-bottomH - s.camOffset(3)) / fwd;
p.rect = [u - wPx / 2, vTop, wPx, vBot - vTop];

% Big enough, and on the image?
onImage = p.rect(1) + p.rect(3) > 1 && p.rect(1) < imgW && ...
          p.rect(2) + p.rect(4) > 1 && p.rect(2) < imgH;
p.inView = wPx >= s.minBoxPx && onImage;
end


%% BLOCKED - is a nearer object covering the same image columns?
function blocked = isBlocked(i, P)
blocked = false;
myLeft  = P{i}.rect(1);
myRight = P{i}.rect(1) + P{i}.rect(3);
for j = 1:numel(P)
    if j == i || ~P{j}.inView || P{j}.dist >= P{i}.dist
        continue
    end
    otherLeft  = P{j}.rect(1);
    otherRight = P{j}.rect(1) + P{j}.rect(3);
    if otherLeft < myRight && otherRight > myLeft      % columns overlap
        blocked = true;
        return
    end
end
end


%% ALLOWED - which colors (indexes into s.colors) a class can be
function allowed = allowedColors(className, s)
% [] if the class isn't listed in s.classColors
allowed = [];
if isfield(s.classColors, className)
    allowed = find(ismember(s.colors, s.classColors.(className)));
end
end


%% SAMPLE - which allowed color is inside a box this frame?
function c = sampleColor(cameraImage, rect, allowed, s)
% c: index into s.colors of the color seen, or 0 for none
c = 0;
imgH = size(cameraImage, 1);
imgW = size(cameraImage, 2);

% Middle part of the box only
cxBox = rect(1) + rect(3) / 2;
cyBox = rect(2) + rect(4) / 2;
w = max(rect(3) * s.sampleShrink, 2);
h = max(rect(4) * s.sampleShrink, 2);
x1 = max(1,    round(cxBox - w / 2));
x2 = min(imgW, round(cxBox + w / 2));
y1 = max(1,    round(cyBox - h / 2));
y2 = min(imgH, round(cyBox + h / 2));
if x2 < x1 || y2 < y1
    return
end

% Hue / saturation / brightness of each pixel
hsv = rgb2hsv(im2double(cameraImage(y1:y2, x1:x2, :)));
H = hsv(:, :, 1);
S = hsv(:, :, 2);
V = hsv(:, :, 3);
colorful = S >= s.satMin & V >= s.valMin;    % ignore grey/white/glare and dark pixels

% Fraction of pixels in each allowed color's hue range; the biggest wins
bestFrac = 0;
for a = allowed
    lo = s.hueRange(a, 1);
    hi = s.hueRange(a, 2);
    if lo <= hi
        inRange = H >= lo & H <= hi;
    else
        inRange = H >= lo | H <= hi;          % wraps around 1 (red)
    end
    frac = mean(colorful(:) & inRange(:));
    if frac >= s.minFrac && frac > bestFrac
        bestFrac = frac;
        c = a;
    end
end
end


%% VOTES - find this track id in memory, or add it
function [memory, k] = findOrAddId(memory, id, nColors)
k = find(memory.ids == id, 1);
if isempty(k)
    memory.ids(end+1, 1)   = id;
    memory.votes(end+1, :) = zeros(1, nColors);
    k = numel(memory.ids);
end
end


%% DECIDE - votes -> one of the allowed colors, or "unknown"
function color = decideColor(votes, allowed, s)
color = "unknown";
v = votes(allowed);            % only this class's colors count
total = sum(v);
if total < s.minVotes
    return
end
[top, i] = max(v);
if top / total >= s.voteShare
    color = s.colors(allowed(i));
end
end
