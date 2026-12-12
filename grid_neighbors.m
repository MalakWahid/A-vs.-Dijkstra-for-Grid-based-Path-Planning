function [neighbors,costs] = grid_neighbors(map,r,c)
%GRID_NEIGHBORS Return legal 8-connected neighbor indices and movement costs.
% Diagonal corner-cutting is forbidden: both adjacent side cells must be free.
    [nRows,nCols] = size(map);
    offsets = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
    neighbors = zeros(8,1);
    costs = zeros(8,1);
    count = 0;

    for i = 1:size(offsets,1)
        dr = offsets(i,1);
        dc = offsets(i,2);
        nr = r + dr;
        nc = c + dc;
        if nr < 1 || nr > nRows || nc < 1 || nc > nCols
            continue;
        end
        if map(nr,nc)
            continue;
        end

        isDiagonal = (dr ~= 0 && dc ~= 0);
        if isDiagonal
            % For a diagonal move, do not pass between touching obstacles.
            if map(r,nc) || map(nr,c)
                continue;
            end
            moveCost = sqrt(2);
        else
            moveCost = 1;
        end

        count = count + 1;
        neighbors(count) = sub2ind([nRows,nCols],nr,nc);
        costs(count) = moveCost;
    end

    neighbors = neighbors(1:count);
    costs = costs(1:count);
end
