function path = reconstruct_path(parent,startIdx,goalIdx,mapSize)
%RECONSTRUCT_PATH Rebuild a [row,col] path using parent node indices.
    idxPath = goalIdx;
    current = goalIdx;
    maxSteps = prod(mapSize) + 1;
    steps = 0;
    while current ~= startIdx
        current = parent(current);
        if current == 0
            path = [];
            return;
        end
        idxPath(end+1) = current; %#ok<AGROW>
        steps = steps + 1;
        if steps > maxSteps
            error('Parent chain contains a cycle.');
        end
    end
    idxPath = fliplr(idxPath);
    [rows,cols] = ind2sub(mapSize,idxPath);
    path = [rows(:),cols(:)];
end
