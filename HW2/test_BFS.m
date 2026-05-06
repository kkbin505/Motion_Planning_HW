%% test_BFS.m
% Verify computeBFStree and computeBFSpath on the grid from E2.8.
%
% Grid layout (5 x 9):   0 = free,  1 = obstacle
%   start = top-left  (row 1, col 1)
%   goal  = bot-right (row 5, col 9)

clear; clc;

%% 1. Define configuration space ------------------------------------------
obstacleMap = [
    0 0 0 0 0 0 0 0 0;
    0 0 1 1 0 0 0 1 0;
    0 0 1 1 1 1 0 1 0;
    0 0 1 1 1 1 0 1 0;
    0 0 0 0 0 0 0 0 0
];

[nRows, nCols] = size(obstacleMap);
N = nRows * nCols;

% Encode (r,c) <-> node index:  idx = (r-1)*nCols + c
rc2idx = @(r,c) (r-1)*nCols + c;
idx2r  = @(idx) ceil(idx / nCols);
idx2c  = @(idx) mod(idx-1, nCols) + 1;

%% 2. Build adjacency table -----------------------------------------------
AdjTable = cell(N, 1);
dirs = [-1 0; 1 0; 0 -1; 0 1];   % 4-connectivity

for r = 1:nRows
    for c = 1:nCols
        idx = rc2idx(r, c);
        if obstacleMap(r, c) == 1
            AdjTable{idx} = [];   % obstacle: no neighbors
            continue;
        end
        nbrs = [];
        for d = 1:4
            nr = r + dirs(d,1);
            nc = c + dirs(d,2);
            if nr >= 1 && nr <= nRows && nc >= 1 && nc <= nCols ...
                    && obstacleMap(nr, nc) == 0
                nbrs(end+1) = rc2idx(nr, nc); %#ok<SAGROW>
            end
        end
        AdjTable{idx} = nbrs;
    end
end

%% 3. Set start / goal ----------------------------------------------------
startNode = rc2idx(1, 1);          % top-left
goalNode  = rc2idx(nRows, nCols);  % bottom-right

fprintf('Start node: %d  (row %d, col %d)\n', startNode, 1, 1);
fprintf('Goal  node: %d  (row %d, col %d)\n', goalNode, nRows, nCols);

%% 4. Compute BFS tree ----------------------------------------------------
parents = computeBFStree(AdjTable, startNode);

reachable = sum(parents >= 0);
fprintf('\nBFS tree built.  Reachable nodes: %d / %d\n', reachable, N);

%% 5. Compute shortest path -----------------------------------------------
path = computeBFSpath(AdjTable, startNode, goalNode);

if isempty(path)
    fprintf('\nNo path found!\n');
else
    fprintf('\nShortest path length: %d steps (%d nodes)\n', ...
        length(path)-1, length(path));
    fprintf('Node sequence: ');
    fprintf('%d ', path);
    fprintf('\n\nGrid coordinates (row, col):\n');
    for k = 1:length(path)
        fprintf('  step %2d: node %2d -> (%d, %d)\n', ...
            k, path(k), idx2r(path(k)), idx2c(path(k)));
    end
end

%% 6. Visualise -----------------------------------------------------------
figure('Name', 'BFS shortest path');
hold on; axis equal; axis ij;

% Draw free / obstacle cells
for r = 1:nRows
    for c = 1:nCols
        x = [c-1 c c c-1 c-1];
        y = [r-1 r-1 r r r-1];
        if obstacleMap(r,c) == 1
            fill(x, y, [0.5 0.5 0.5]);   % grey = obstacle
        else
            fill(x, y, [0.95 0.95 0.95]);
        end
        plot(x, y, 'k-', 'LineWidth', 0.3);
    end
end

% Draw all BFS tree edges
for node = 1:N
    p = parents(node);
    if p > 0
        r1 = idx2r(p);   c1 = idx2c(p);
        r2 = idx2r(node); c2 = idx2c(node);
        plot([c1-0.5 c2-0.5], [r1-0.5 r2-0.5], ...
            'b-', 'LineWidth', 0.8, 'Color', [0.6 0.8 1]);
    end
end

% Draw shortest path
if ~isempty(path)
    px = arrayfun(@(n) idx2c(n)-0.5, path);
    py = arrayfun(@(n) idx2r(n)-0.5, path);
    plot(px, py, 'r-', 'LineWidth', 2.5);
end

% Mark start and goal
plot(idx2c(startNode)-0.5, idx2r(startNode)-0.5, ...
    'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 10);
plot(idx2c(goalNode)-0.5, idx2r(goalNode)-0.5, ...
    'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 10);
text(idx2c(startNode)-0.5, idx2r(startNode)-0.5-0.35, ...
    'start', 'HorizontalAlignment','center','FontSize',9,'FontWeight','bold');
text(idx2c(goalNode)-0.5, idx2r(goalNode)-0.5+0.4, ...
    'goal', 'HorizontalAlignment','center','FontSize',9,'FontWeight','bold');

xlim([0 nCols]); ylim([0 nRows]);
set(gca,'XTick',0:nCols,'YTick',0:nRows);
title(sprintf('BFS shortest path  (%d steps)', length(path)-1));
xlabel('column'); ylabel('row');

%% 7. Unit tests on simple graphs ----------------------------------------
fprintf('\n--- Unit tests ---\n');

% Test 1: linear chain 1-2-3-4-5
Alin = {[2]; [1 3]; [2 4]; [3 5]; [4]};
p = computeBFSpath(Alin, 1, 5);
assert(isequal(p, [1 2 3 4 5]), 'Linear chain test failed');
fprintf('Test 1 passed: linear chain 1->5\n');

% Test 2: disconnected graph
Adis = {[2]; [1]; [4]; [3]};
p = computeBFSpath(Adis, 1, 4);
assert(isempty(p), 'Disconnected graph test failed');
fprintf('Test 2 passed: disconnected graph returns []\n');

% Test 3: start == goal
p = computeBFSpath(Alin, 3, 3);
assert(isequal(p, [3]), 'Start==goal test failed');
fprintf('Test 3 passed: start == goal\n');

% Test 4: parents(start) == 0 for every graph
parents_lin = computeBFStree(Alin, 2);
assert(parents_lin(2) == 0, 'Root parent must be 0');
fprintf('Test 4 passed: root parent = 0\n');

fprintf('\nAll tests passed.\n');
