function L = path_length(path)
%PATH_LENGTH Geometric length in grid units for a [row,col] path.
% Orthogonal steps cost 1; diagonal steps cost sqrt(2).
    if isempty(path) || size(path,1) < 2
        L = 0;
        return;
    end
    delta = diff(path,1,1);
    L = sum(sqrt(sum(delta.^2,2)));
end
