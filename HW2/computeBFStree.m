function parents = computeBFStree(AdjTable, start)
% computeBFStree  Build a BFS tree from a graph given as an adjacency list.
%
% Input:
%   AdjTable : cell array of length N, AdjTable{i} = row vector of
%              neighbor node indices of node i
%   start    : integer index of the start node (1-based)
%
% Output:
%   parents  : 1-by-N vector where parents(i) is the parent of node i in
%              the BFS tree.  parents(start) = 0 (root).
%              Nodes not reachable from start keep value -1.

% ---- input validation ------------------------------------------------
if ~iscell(AdjTable) || isempty(AdjTable)
    error('computeBFStree: AdjTable must be a non-empty cell array.');
end
N = numel(AdjTable);
if ~isscalar(start) || start < 1 || start > N || start ~= round(start)
    error('computeBFStree: start must be an integer in [1, %d].', N);
end

% ---- initialisation --------------------------------------------------
parents = -ones(1, N);   % -1 = not visited
parents(start) = 0;      %  0 = root (no parent)

queue = start;

% ---- BFS loop --------------------------------------------------------
while ~isempty(queue)
    current  = queue(1);
    queue    = queue(2:end);

    for neighbor = AdjTable{current}
        if parents(neighbor) == -1      % not yet visited
            parents(neighbor) = current;
            queue = [queue, neighbor]; %#ok<AGROW>
        end
    end
end
end
