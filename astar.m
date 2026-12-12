function [path, totalCost, expandedNodes] = astar(map, startNode, goalNode)
%ASTAR Find a lowest-cost path through a binary occupancy grid using A*.
% map: logical/numeric matrix; 0 = free, nonzero = obstacle.
% startNode and goalNode: [row, col].
% Outputs:
%   path           N-by-2 matrix of [row,col], start to goal; [] if no path
%   totalCost      optimal path cost; Inf if no path
%   expandedNodes  number of nodes processed

    validate_inputs(map, startNode, goalNode);
    map = logical(map);
    [nRows,nCols] = size(map);
    startIdx = sub2ind([nRows,nCols], startNode(1), startNode(2));
    goalIdx  = sub2ind([nRows,nCols], goalNode(1), goalNode(2));

    path = [];
    totalCost = Inf;
    expandedNodes = 0;
    if map(startIdx) || map(goalIdx)
        return;
    end
    if startIdx == goalIdx
        path = startNode;
        totalCost = 0;
        return;
    end

    numNodes = numel(map);
    gScore = inf(numNodes,1);
    parent = zeros(numNodes,1);
    closed = false(numNodes,1);
    gScore(startIdx) = 0;

    % Binary heap stores [f-score, g-score, node-index].
    heap = zeros(max(64, numNodes),3);
    heapSize = 0;
    h0 = octile_heuristic(startNode, goalNode);
    [heap,heapSize] = heap_push(heap,heapSize,[h0,0,startIdx]);

    while heapSize > 0
        [item,heap,heapSize] = heap_pop(heap,heapSize);
        current = item(3);
        queuedG = item(2);

        % Ignore outdated heap entries and already-expanded nodes.
        if closed(current) || queuedG > gScore(current) + 1e-12
            continue;
        end

        if current == goalIdx
            totalCost = gScore(goalIdx);
            path = reconstruct_path(parent, startIdx, goalIdx, [nRows,nCols]);
            return;
        end

        closed(current) = true;
        expandedNodes = expandedNodes + 1;
        [r,c] = ind2sub([nRows,nCols],current);
        [neighbors,costs] = grid_neighbors(map,r,c);

        for k = 1:numel(neighbors)
            nb = neighbors(k);
            if closed(nb), continue; end
            tentativeG = gScore(current) + costs(k);
            if tentativeG + 1e-12 < gScore(nb)
                gScore(nb) = tentativeG;
                parent(nb) = current;
                [nr,nc] = ind2sub([nRows,nCols],nb);
                h = octile_heuristic([nr,nc],goalNode);
                [heap,heapSize] = heap_push(heap,heapSize,[tentativeG+h,tentativeG,nb]);
            end
        end
    end
end

function h = octile_heuristic(a,b)
    dr = abs(a(1)-b(1));
    dc = abs(a(2)-b(2));
    h = max(dr,dc) + (sqrt(2)-1)*min(dr,dc);
end

function validate_inputs(map,startNode,goalNode)
    if ~ismatrix(map) || isempty(map)
        error('map must be a non-empty 2-D matrix.');
    end
    if numel(startNode) ~= 2 || numel(goalNode) ~= 2
        error('startNode and goalNode must each be [row,col].');
    end
    points = [startNode(:); goalNode(:)];
    if any(~isfinite(points)) || any(points ~= floor(points))
        error('Start and goal coordinates must be finite integers.');
    end
    if any(startNode < 1) || startNode(1)>size(map,1) || startNode(2)>size(map,2) || ...
       any(goalNode < 1) || goalNode(1)>size(map,1) || goalNode(2)>size(map,2)
        error('Start and goal must lie inside the map.');
    end
end

function [heap,sz] = heap_push(heap,sz,item)
    sz = sz + 1;
    if sz > size(heap,1)
        heap = [heap; zeros(size(heap,1),3)]; %#ok<AGROW>
    end
    i = sz;
    while i > 1
        p = floor(i/2);
        if heap(p,1) <= item(1), break; end
        heap(i,:) = heap(p,:);
        i = p;
    end
    heap(i,:) = item;
end

function [item,heap,sz] = heap_pop(heap,sz)
    item = heap(1,:);
    last = heap(sz,:);
    sz = sz - 1;
    if sz == 0, return; end
    i = 1;
    while true
        left = 2*i; right = left+1;
        if left > sz, break; end
        child = left;
        if right <= sz && heap(right,1) < heap(left,1)
            child = right;
        end
        if last(1) <= heap(child,1), break; end
        heap(i,:) = heap(child,:);
        i = child;
    end
    heap(i,:) = last;
end
