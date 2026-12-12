function [path, totalCost, expandedNodes] = dijkstra(map, startNode, goalNode)
%DIJKSTRA Find a lowest-cost path through a binary occupancy grid.
% map: logical/numeric matrix; 0 = free, nonzero = obstacle.
% startNode and goalNode: [row, col].
% Outputs match astar.m.

    if ~ismatrix(map) || isempty(map)
        error('map must be a non-empty 2-D matrix.');
    end
    if numel(startNode) ~= 2 || numel(goalNode) ~= 2
        error('startNode and goalNode must each be [row,col].');
    end
    if any(startNode ~= floor(startNode)) || any(goalNode ~= floor(goalNode)) || ...
       any(startNode < 1) || startNode(1)>size(map,1) || startNode(2)>size(map,2) || ...
       any(goalNode < 1) || goalNode(1)>size(map,1) || goalNode(2)>size(map,2)
        error('Start and goal must be valid integer coordinates inside the map.');
    end

    map = logical(map);
    [nRows,nCols] = size(map);
    startIdx = sub2ind([nRows,nCols],startNode(1),startNode(2));
    goalIdx = sub2ind([nRows,nCols],goalNode(1),goalNode(2));
    path = [];
    totalCost = Inf;
    expandedNodes = 0;
    if map(startIdx) || map(goalIdx), return; end
    if startIdx == goalIdx
        path = startNode;
        totalCost = 0;
        return;
    end

    numNodes = numel(map);
    dist = inf(numNodes,1);
    parent = zeros(numNodes,1);
    closed = false(numNodes,1);
    dist(startIdx) = 0;

    % Binary heap stores [distance, distance, node-index].
    heap = zeros(max(64,numNodes),3);
    heapSize = 0;
    [heap,heapSize] = heap_push(heap,heapSize,[0,0,startIdx]);

    while heapSize > 0
        [item,heap,heapSize] = heap_pop(heap,heapSize);
        current = item(3);
        queuedDistance = item(1);
        if closed(current) || queuedDistance > dist(current) + 1e-12
            continue;
        end
        if current == goalIdx
            totalCost = dist(goalIdx);
            path = reconstruct_path(parent,startIdx,goalIdx,[nRows,nCols]);
            return;
        end

        closed(current) = true;
        expandedNodes = expandedNodes + 1;
        [r,c] = ind2sub([nRows,nCols],current);
        [neighbors,costs] = grid_neighbors(map,r,c);

        for k = 1:numel(neighbors)
            nb = neighbors(k);
            if closed(nb), continue; end
            alt = dist(current) + costs(k);
            if alt + 1e-12 < dist(nb)
                dist(nb) = alt;
                parent(nb) = current;
                [heap,heapSize] = heap_push(heap,heapSize,[alt,alt,nb]);
            end
        end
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
