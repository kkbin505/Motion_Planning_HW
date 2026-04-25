%% Bug 0 Robot Path Planning Algorithm
% Expert: Antigravity AI
% Description: Implementation of sensor-based Bug 0 obstacle avoidance algorithm, 
% including state machine transitions, collision detection, and visualization.

clear; clc; close all;

%% 1. Environment Initialization and Parameter Settings
% Start and Goal positions
start_pos = [7, 2];
goal_pos = [1, 8];

% Movement settings
step_size = 0.1;
max_steps = 1000;
arrival_threshold = 0.15;

% Obstacles list (Cell array)
% Each matrix is Nx2, representing vertices ordered counter-clockwise or clockwise
obstaclesList = { ...
    [3, 2; 4, 2; 4, 9; 3, 9], ...              % O1: Vertical bar
    [5, 1; 6, 1; 6, 4; 10, 4; 10, 5; 5, 5]    % O2: L-shape (hugging p_start)
};

%% 2. Bug 0 Algorithm Core (State Machine)
current_pos = start_pos;
path = current_pos;
step_count = 0;

% State definitions:
% 0: Goal Seeking
% 1: Wall Following
state = 0; 

% Wall following helper variables
wall_following_dir = 1; % 1 for CCW/left turn, -1 for CW/right turn

while norm(current_pos - goal_pos) > arrival_threshold && step_count < max_steps
    step_count = step_count + 1;
    
    % Calculate unit vector towards the goal
    vec_to_goal = goal_pos - current_pos;
    dir_to_goal = vec_to_goal / norm(vec_to_goal);
    
    if state == 0
        %% State 0: Move towards the goal
        next_pos_test = current_pos + dir_to_goal * step_size;
        
        if checkCollision(next_pos_test, obstaclesList)
            % Collision detected, switch to wall following mode
            state = 1;
        else
            % No obstacle, proceed forward
            current_pos = next_pos_test;
        end
        
    elseif state == 1
        %% State 1: Wall Following
        % Bug 0 Core Logic: Leave wall following as soon as the path to the goal is clear
        next_pos_to_goal = current_pos + dir_to_goal * step_size;
        
        if ~checkCollision(next_pos_to_goal, obstaclesList)
            % Leave point: Path to the goal becomes free again
            state = 0;
            current_pos = next_pos_to_goal;
        else
            % Continue following the boundary
            % Calculate stepping direction: Rotate from the blocked direction until a free path is found
            % We look for the first non-colliding angle to hug the boundary
            found_next_step = false;
            
            % Search for a free direction by rotating from the current goal direction
            for angle = 10:10:360
                % Construct rotation matrix (sign depends on rotation direction)
                rot_angle = angle * wall_following_dir;
                R = [cosd(rot_angle), -sind(rot_angle); sind(rot_angle), cosd(rot_angle)];
                
                test_dir = (dir_to_goal * R');
                test_pos = current_pos + test_dir * step_size;
                
                if ~checkCollision(test_pos, obstaclesList)
                    current_pos = test_pos;
                    found_next_step = true;
                    break;
                end
            end
            
            if ~found_next_step
                warning('Robot trapped or sensor error.');
                break;
            end
        end
    end
    
    % Append current position to the path
    path = [path; current_pos];
end

%% 3. Visualization of Results
figure('Color', 'w', 'Name', 'Bug 0 Algorithm Simulation');
hold on; grid on; axis equal;

% Plot obstacles
for i = 1:length(obstaclesList)
    obs = obstaclesList{i};
    % Close polygons for filling
    fill(obs(:,1), obs(:,2), [0.7 0.7 0.7], 'EdgeColor', 'k', 'LineWidth', 1.2);
end

% Plot path
plot(path(:,1), path(:,2), 'b-', 'LineWidth', 2, 'DisplayName', 'Robot Path');

% Plot Start and Goal
plot(start_pos(1), start_pos(2), 'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot(goal_pos(1), goal_pos(2), 'rp', 'MarkerSize', 15, 'MarkerFaceColor', 'r', 'DisplayName', 'Goal');

% Figure styling
xlabel('X (meters)');
ylabel('Y (meters)');
title(sprintf('Bug 0 Path Planning (Steps: %d)', step_count));
legend('show', 'Location', 'bestoutside');
set(gca, 'FontSize', 12);

% Output results
if norm(current_pos - goal_pos) <= arrival_threshold
    fprintf('Goal reached successfully! Total steps: %d\n', step_count);
else
    fprintf('Failed to reach the goal within maximum steps.\n');
end

%% 4. Helper Function: Collision Detection
function isHit = checkCollision(point, obstaclesList)
    % point: [x, y]
    % obstaclesList: cell array of polygons
    isHit = false;
    for i = 1:length(obstaclesList)
        obs = obstaclesList{i};
        % Use inpolygon to detect if a point is inside or on the boundary of a polygon
        if inpolygon(point(1), point(2), obs(:,1), obs(:,2))
            isHit = true;
            return;
        end
    end
end
