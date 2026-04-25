% Test suite for Bug1 Navigation Algorithm
% Tests path planning with obstacle avoidance

clear all; close all;

% Change to script directory and add to path
script_path = fileparts(mfilename('fullpath'));
cd(script_path);
addpath(pwd);

fprintf('========================================\n');
fprintf('      Bug 1 Navigation Algorithm Test\n');
fprintf('========================================\n\n');

% Test Case 1: Simple path without obstacles
fprintf('Test 1: Simple path without obstacles\n');
q_start = [0, 0];
q_goal = [10, 0];
obstacles = {};  % No obstacles
[path, status] = bug1Algorithm(q_start, q_goal, obstacles, 500);
fprintf('  Status: %s\n', status);
fprintf('  Path length: %d steps\n', size(path, 1));
if strcmp(status, 'success')
    fprintf('  ✓ PASS: Robot reached goal\n');
else
    fprintf('  ✗ FAIL: Robot did not reach goal\n');
end

% Visualize
figure('Name', 'Test 1: No Obstacles');
plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5);
hold on;
plot(q_start(1), q_start(2), 'go', 'MarkerSize', 10, 'DisplayName', 'Start');
plot(q_goal(1), q_goal(2), 'r*', 'MarkerSize', 15, 'DisplayName', 'Goal');
grid on; axis equal; xlabel('X'); ylabel('Y');
title('Test 1: Simple Path');
legend;

% Test Case 2: Path with single rectangular obstacle
fprintf('\nTest 2: Path with rectangular obstacle\n');
q_start = [0, 0];
q_goal = [10, 5];
% Rectangular obstacle: [3, 1] to [7, 4]
obstacle1 = [3, 1; 7, 1; 7, 4; 3, 4];
obstacles = {obstacle1};
[path, status] = bug1Algorithm(q_start, q_goal, obstacles, 2000);
fprintf('  Status: %s\n', status);
fprintf('  Path length: %d steps\n', size(path, 1));
if strcmp(status, 'success')
    fprintf('  ✓ PASS: Robot navigated around obstacle\n');
else
    fprintf('  ✗ FAIL: Robot could not reach goal\n');
end

% Visualize
figure('Name', 'Test 2: Rectangular Obstacle');
plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Robot Path');
hold on;
plot(q_start(1), q_start(2), 'go', 'MarkerSize', 10, 'DisplayName', 'Start');
plot(q_goal(1), q_goal(2), 'r*', 'MarkerSize', 15, 'DisplayName', 'Goal');
% Draw obstacle
obs = obstacle1;
patch(obs(:,1), obs(:,2), 'k', 'FaceAlpha', 0.3, 'DisplayName', 'Obstacle');
grid on; axis equal; xlabel('X'); ylabel('Y');
ax = gca;
xlim(ax, [-1, 11]); ylim(ax, [-1, 6]);
title('Test 2: Obstacle Avoidance');
legend;

% Test Case 3: Path with multiple obstacles
fprintf('\nTest 3: Path with multiple obstacles\n');
q_start = [0, 0];
q_goal = [12, 6];
% Obstacle 1: Rectangle
obstacle1 = [2, 1; 5, 1; 5, 4; 2, 4];
% Obstacle 2: Triangle
obstacle2 = [7, 2; 10, 2; 8.5, 5];
obstacles = {obstacle1, obstacle2};
[path, status] = bug1Algorithm(q_start, q_goal, obstacles, 3000);
fprintf('  Status: %s\n', status);
fprintf('  Path length: %d steps\n', size(path, 1));
if strcmp(status, 'success')
    fprintf('  ✓ PASS: Robot navigated multiple obstacles\n');
else
    fprintf('  ✗ FAIL: Robot could not reach goal\n');
end

% Visualize
figure('Name', 'Test 3: Multiple Obstacles');
plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Robot Path');
hold on;
plot(q_start(1), q_start(2), 'go', 'MarkerSize', 10, 'DisplayName', 'Start');
plot(q_goal(1), q_goal(2), 'r*', 'MarkerSize', 15, 'DisplayName', 'Goal');
% Draw obstacles
obs1 = obstacle1;
patch(obs1(:,1), obs1(:,2), 'k', 'FaceAlpha', 0.3, 'DisplayName', 'Obstacles');
obs2 = obstacle2;
patch(obs2(:,1), obs2(:,2), 'k', 'FaceAlpha', 0.3);
grid on; axis equal; xlabel('X'); ylabel('Y');
ax = gca;
xlim(ax, [-1, 13]); ylim(ax, [-1, 7]);
title('Test 3: Multiple Obstacles');
legend;

% Test Case 4: Path with polygon obstacle (pentagon)
fprintf('\nTest 4: Path with pentagon obstacle\n');
q_start = [0, 0];
q_goal = [10, 8];
% Pentagon obstacle
angles = linspace(0, 2*pi, 6);
obstacle_pentagon = [5, 4] + 2 * [cos(angles(1:5))', sin(angles(1:5))'];
obstacles = {obstacle_pentagon};
[path, status] = bug1Algorithm(q_start, q_goal, obstacles, 2000);
fprintf('  Status: %s\n', status);
fprintf('  Path length: %d steps\n', size(path, 1));
if strcmp(status, 'success')
    fprintf('  ✓ PASS: Robot navigated polygon obstacle\n');
else
    fprintf('  ✗ FAIL: Robot could not reach goal\n');
end

% Visualize
figure('Name', 'Test 4: Pentagon Obstacle');
plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Robot Path');
hold on;
plot(q_start(1), q_start(2), 'go', 'MarkerSize', 10, 'DisplayName', 'Start');
plot(q_goal(1), q_goal(2), 'r*', 'MarkerSize', 15, 'DisplayName', 'Goal');
% Draw obstacle
obs = obstacle_pentagon;
patch(obs(:,1), obs(:,2), 'k', 'FaceAlpha', 0.3, 'DisplayName', 'Obstacle');
grid on; axis equal; xlabel('X'); ylabel('Y');
ax = gca;
xlim(ax, [-1, 11]); ylim(ax, [-1, 9]);
title('Test 4: Pentagon Obstacle');
legend;

% Test Case 5: Narrow corridor scenario
fprintf('\nTest 5: Narrow corridor scenario\n');
q_start = [0, 0];
q_goal = [12, 5];
% Two obstacles creating a narrow corridor
obstacle1 = [3, 0; 6, 0; 6, 3; 3, 3];      % Lower obstacle
obstacle2 = [7, 2; 10, 2; 10, 5; 7, 5];    % Upper obstacle
obstacles = {obstacle1, obstacle2};
[path, status] = bug1Algorithm(q_start, q_goal, obstacles, 3000);
fprintf('  Status: %s\n', status);
fprintf('  Path length: %d steps\n', size(path, 1));
if strcmp(status, 'success')
    fprintf('  ✓ PASS: Robot navigated narrow corridor\n');
else
    fprintf('  ✗ FAIL: Robot could not navigate corridor\n');
end

% Visualize
figure('Name', 'Test 5: Narrow Corridor');
plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Robot Path');
hold on;
plot(q_start(1), q_start(2), 'go', 'MarkerSize', 10, 'DisplayName', 'Start');
plot(q_goal(1), q_goal(2), 'r*', 'MarkerSize', 15, 'DisplayName', 'Goal');
% Draw obstacles
patch(obstacle1(:,1), obstacle1(:,2), 'k', 'FaceAlpha', 0.3, 'DisplayName', 'Obstacles');
patch(obstacle2(:,1), obstacle2(:,2), 'k', 'FaceAlpha', 0.3);
grid on; axis equal; xlabel('X'); ylabel('Y');
ax = gca;
xlim(ax, [-1, 13]); ylim(ax, [-1, 6]);
title('Test 5: Narrow Corridor');
legend;

fprintf('\n========================================\n');
fprintf('All tests completed\n');
fprintf('========================================\n');
