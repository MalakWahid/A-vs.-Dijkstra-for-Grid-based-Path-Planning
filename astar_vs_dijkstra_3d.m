%% A* vs Dijkstra - 3D Grid-Based Path Planning
% Save as: astar_vs_dijkstra_3d.m
% No special MATLAB toolboxes are required.
% Grid values: 0 = free cell, 1 = obstacle.
% Movement: 26-connected 3D grid, with Euclidean step costs.
% Diagonal moves are rejected if the straight segment intersects an obstacle cell.

clear; clc; close all;

%% 1) Create a 3D grid
nx = 20; ny = 20; nz = 10;
occ = false(nx, ny, nz);  % true means obstacle

% Example obstacle walls with gaps
occ(7:8, 2:16, 2:8) = true;
occ(7:8, 10:12, 2:8) = false;  % gap in wall 1

occ(12:13, 5:20, 2:9) = true;
occ(12:13, 15:17, 2:9) = false; % gap in wall 2

% A few block obstacles
occ(3:5, 12:14, 2:5) = true;
occ(15:17, 3:5, 3:7) = true;

start = [2 2 2];      % [x y z]
goal  = [19 19 9];    % [x y z]

% Ensure start and goal are free
occ(start(1),start(2),start(3)) = false;
occ(goal(1),goal(2),goal(3)) = false;

%% 2) Run Dijkstra and A*
fprintf('Running Dijkstra...\n');
tic;
[pathD, expandedD, foundD] = gridSearch3D(occ, start, goal, false);
timeD = toc;

fprintf('Running A*...\n');
tic;
[pathA, expandedA, foundA] = gridSearch3D(occ, start, goal, true);
timeA = toc;

%% 3) Report metrics
fprintf('\n=========== RESULTS ===========\n');
printResult('Dijkstra', pathD, expandedD, foundD, timeD);
printResult('A*',       pathA, expandedA, foundA, timeA);

if foundD && foundA
    lenD = pathLength3D(pathD);
    lenA = pathLength3D(pathA);
    fprintf('\nPath-length difference (A* - Dijkstra): %.6f\n', lenA-lenD);
    if abs(lenD-lenA) < 1e-8
        fprintf('Both algorithms found paths with equal cost (within tolerance).\n');
    else
        fprintf('Note: verify movement/corner-cutting rules if costs differ unexpectedly.\n');
    end
end

%% 4) Visualize both paths in 3D
figure('Color','w','Name','A* vs Dijkstra - 3D Path Planning');
tiledlayout(1,2,'Padding','compact','TileSpacing','compact');

nexttile;
drawScene3D(occ, start, goal, pathD, 'Dijkstra 3D Path');

nexttile;
drawScene3D(occ, start, goal, pathA, 'A* 3D Path');

%% 5) Plot metric comparison
figure('Color','w','Name','Algorithm Performance Comparison');
tiledlayout(1,3,'Padding','compact','TileSpacing','compact');

nexttile;
bar([timeD timeA]);
set(gca,'XTickLabel',{'Dijkstra','A*'});
ylabel('Seconds'); title('Running Time'); grid on;

nexttile;
bar([expandedD expandedA]);
set(gca,'XTickLabel',{'Dijkstra','A*'});
ylabel('Nodes'); title('Expanded Nodes'); grid on;

nexttile;
if foundD && foundA
    bar([pathLength3D(pathD) pathLength3D(pathA)]);
else
    bar([NaN NaN]);
end
set(gca,'XTickLabel',{'Dijkstra','A*'});
ylabel('Grid distance'); title('Path Length'); grid on;

%% ===== Local functions =====

function [path, expandedCount, found] = gridSearch3D(occ, start, goal, useHeuristic)
    dims = size(occ);
    total = numel(occ);
    startIdx = sub2ind(dims,start(1),start(2),start(3));
    goalIdx  = sub2ind(dims,goal(1),goal(2),goal(3));

    gScore = inf(total,1);
    fScore = inf(total,1);
    parent = zeros(total,1,'uint32');
    closed = false(total,1);
    inOpen = false(total,1);

    gScore(startIdx) = 0;
    if useHeuristic
        fScore(startIdx) = heuristic3D(start,goal);
    else
        fScore(startIdx) = 0;
    end

    % Simple binary min-heap storing [priority, linearIndex].
    heap = zeros(total*4,2);
    heapSize = 0;
    [heap,heapSize] = heapPush(heap,heapSize,fScore(startIdx),startIdx);
    inOpen(startIdx) = true;
    expandedCount = 0;
    found = false;
    offsets = makeOffsets26();

    while heapSize > 0
        [heap,heapSize,currentPriority,current] = heapPop(heap,heapSize);
        current = double(current);

        % Ignore stale heap entries
        if closed(current)
            continue;
        end
        expected = fScore(current);
        if currentPriority > expected + 1e-10
            continue;
        end

        if current == goalIdx
            found = true;
            break;
        end

        closed(current) = true;
        inOpen(current) = false;
        expandedCount = expandedCount + 1;
        [cx,cy,cz] = ind2sub(dims,current);
        cur = [cx cy cz];

        for k = 1:size(offsets,1)
            step = offsets(k,:);
            nb = cur + step;

            if any(nb < 1) || nb(1)>dims(1) || nb(2)>dims(2) || nb(3)>dims(3)
                continue;
            end
            if occ(nb(1),nb(2),nb(3))
                continue;
            end

            % Reject diagonal corner-cutting: all intermediate cells
            % along the move must be free.
            if ~moveIsClear3D(occ,cur,nb)
                continue;
            end

            nbIdx = sub2ind(dims,nb(1),nb(2),nb(3));
            if closed(nbIdx)
                continue;
            end

            stepCost = norm(step,2);
            tentativeG = gScore(current) + stepCost;

            if tentativeG + 1e-10 < gScore(nbIdx)
                parent(nbIdx) = uint32(current);
                gScore(nbIdx) = tentativeG;
                if useHeuristic
                    fScore(nbIdx) = tentativeG + heuristic3D(nb,goal);
                else
                    fScore(nbIdx) = tentativeG;
                end
                [heap,heapSize] = heapPush(heap,heapSize,fScore(nbIdx),nbIdx);
                inOpen(nbIdx) = true;
            end
        end
    end

    path = zeros(0,3);
    if found
        idx = goalIdx;
        while idx ~= 0
            [x,y,z] = ind2sub(dims,double(idx));
            path = [x y z; path]; %#ok<AGROW>
            if idx == startIdx
                break;
            end
            idx = double(parent(idx));
        end
        if isempty(path) || any(path(1,:) ~= start)
            path = zeros(0,3);
            found = false;
        end
    end
end

function h = heuristic3D(a,b)
    % Euclidean distance is admissible for Euclidean 26-neighbor costs.
    h = norm(double(a)-double(b),2);
end

function offsets = makeOffsets26()
    offsets = [];
    for dx = -1:1
        for dy = -1:1
            for dz = -1:1
                if dx==0 && dy==0 && dz==0
                    continue;
                end
                offsets(end+1,:) = [dx dy dz]; %#ok<AGROW>
            end
        end
    end
end

function clearMove = moveIsClear3D(occ,a,b)
    % Sample the segment between cell centers. For each sampled point,
    % its containing grid cell must be free. This blocks many diagonal
    % moves that would cut through occupied cells.
    delta = b-a;
    n = max(2, 10*max(abs(delta))+1);
    clearMove = true;
    for i = 1:n
        t = i/(n+1);
        p = round(a + t*delta);
        p = max([1 1 1], min(size(occ),p));
        if occ(p(1),p(2),p(3))
            clearMove = false;
            return;
        end
    end
end

function [heap,sz] = heapPush(heap,sz,priority,index)
    sz = sz + 1;
    if sz > size(heap,1)
        heap = [heap; zeros(size(heap,1),2)]; %#ok<AGROW>
    end
    i = sz;
    heap(i,:) = [priority index];
    while i > 1
        p = floor(i/2);
        if heap(p,1) <= heap(i,1)
            break;
        end
        tmp = heap(p,:); heap(p,:) = heap(i,:); heap(i,:) = tmp;
        i = p;
    end
end

function [heap,sz,priority,index] = heapPop(heap,sz)
    priority = heap(1,1);
    index = heap(1,2);
    heap(1,:) = heap(sz,:);
    sz = sz - 1;
    i = 1;
    while true
        left = 2*i; right = left+1; smallest = i;
        if left <= sz && heap(left,1) < heap(smallest,1)
            smallest = left;
        end
        if right <= sz && heap(right,1) < heap(smallest,1)
            smallest = right;
        end
        if smallest == i
            break;
        end
        tmp = heap(i,:); heap(i,:) = heap(smallest,:); heap(smallest,:) = tmp;
        i = smallest;
    end
end

function L = pathLength3D(path)
    if size(path,1) < 2
        L = 0;
    else
        diffs = diff(path,1,1);
        L = sum(sqrt(sum(diffs.^2,2)));
    end
end

function printResult(name,path,expanded,found,elapsed)
    fprintf('\n%s:\n',name);
    fprintf('  Found path      : %s\n',string(found));
    fprintf('  Running time    : %.6f s\n',elapsed);
    fprintf('  Expanded nodes  : %d\n',expanded);
    if found
        fprintf('  Path length     : %.4f\n',pathLength3D(path));
        fprintf('  Path points     : %d\n',size(path,1));
    else
        fprintf('  Path length     : N/A (no path found)\n');
    end
end

function drawScene3D(occ,start,goal,path,plotTitle)
    hold on; grid on; axis equal;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title(plotTitle);
    [ox,oy,oz] = ind2sub(size(occ),find(occ));
    if ~isempty(ox)
        scatter3(ox,oy,oz,28,[0.25 0.25 0.25],'s','filled', ...
            'DisplayName','Obstacles');
    end
    if ~isempty(path)
        plot3(path(:,1),path(:,2),path(:,3),'-','Color',[0.0 0.45 0.85], ...
            'LineWidth',2.5,'DisplayName','Path');
    end
    scatter3(start(1),start(2),start(3),100,[0.1 0.7 0.2],'filled', ...
        'MarkerEdgeColor','k','DisplayName','Start');
    scatter3(goal(1),goal(2),goal(3),100,[0.9 0.15 0.15],'filled', ...
        'MarkerEdgeColor','k','DisplayName','Goal');
    xlim([1 size(occ,1)]); ylim([1 size(occ,2)]); zlim([1 size(occ,3)]);
    view(3); rotate3d on;
    legend('Location','best');
    hold off;
end
