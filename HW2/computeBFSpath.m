function path = computeBFSpath(AdjTable, start, goal)
% computeBFSpath  Find the shortest path (BFS) between start and goal.
%
% Input:
%   AdjTable : cell array adjacency list (see computeBFStree)
%   start    : start node index (1-based)
%   goal     : goal node index  (1-based)
%
% Output:
%   path : row vector of node indices [start, ..., goal].
%          Returns [] if goal is not reachable from start.

% ---- input validation ------------------------------------------------
if ~iscell(AdjTable) || isempty(AdjTable)
    error('computeBFSpath: AdjTable must be a non-empty cell array.');
end
N = numel(AdjTable);
if ~isscalar(start) || start < 1 || start > N || start ~= round(start)
    error('computeBFSpath: start must be an integer in [1, %d].', N);
end
if ~isscalar(goal) || goal < 1 || goal > N || goal ~= round(goal)
    error('computeBFSpath: goal must be an integer in [1, %d].', N);
end

% ---- trivial case ----------------------------------------------------
if start == goal
    path = start;
    return;
end

% ---- compute BFS tree ------------------------------------------------
parents = computeBFStree(AdjTable, start);

% ---- check reachability ----------------------------------------------
if parents(goal) == -1
    warning('computeBFSpath: goal node %d is not reachable from start node %d.', goal, start);
    path = [];
    return;
end

% ---- trace path from goal back to start ------------------------------
path    = [];
current = goal;
while current ~= 0
    path    = [current, path]; %#ok<AGROW>
    current = parents(current);
end
end
