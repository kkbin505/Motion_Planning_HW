function [path, status] = bug1Algorithm(q_start, q_goal, obstacles, max_iterations)
    % Bug 1 Navigation Algorithm
    %
    % Input:
    %   q_start: starting position [x, y]
    %   q_goal: goal position [x, y]
    %   obstacles: cell array of polygons, each polygon is an Nx2 matrix
    %   max_iterations: maximum number of steps (default 10000)
    %
    % Output:
    %   path: sequence of positions visited (Mx2 matrix)
    %   status: 'success' if goal reached, 'failure' if max iterations exceeded
    
    if nargin < 4
        max_iterations = 10000;
    end
    
    % Algorithm parameters
    step_size = 0.1;           % Distance per step
    goal_threshold = 0.3;      % Distance to goal considered "reached"
    hit_threshold = 0.25;      % Distance threshold to detect collision
    
    % Initialize path
    path = q_start;
    q_current = q_start;
    
    % State variables
    state = 'moving_to_goal';  % 'moving_to_goal', 'circumnavigating', 'second_lap'
    phit = [];                 % Hit point
    d_at_hit = inf;            % Distance to goal at hit point
    min_distance = inf;        % Minimum distance recorded during first lap
    leave_point = [];          % Point to leave obstacle (minimum distance point)
    hit_obstacle_id = -1;      % Which obstacle was hit
    circumnavigation_distance = 0;  % Distance traveled during circumnavigation
    first_lap_distance = inf;  % Distance traveled during first lap
    
    iteration = 0;
    
    while iteration < max_iterations
        iteration = iteration + 1;
        
        % Check if reached goal
        d_to_goal = norm(q_current - q_goal);
        if d_to_goal < goal_threshold
            status = 'success';
            return;
        end
        
        % Direction toward goal
        dir_to_goal = [0, 0];
        if d_to_goal > 0
            dir_to_goal = (q_goal - q_current) / d_to_goal;
        end
        
        switch state
            case 'moving_to_goal'
                % Try to move toward goal
                q_new = q_current + step_size * dir_to_goal;
                
                % Check collision with obstacles
                collision_detected = false;
                for obs_id = 1:length(obstacles)
                    obs = obstacles{obs_id};
                    [d_to_obs, ~, ~] = computeDistancePointToPolygon(q_new, obs);
                    
                    if d_to_obs < hit_threshold
                        % Hit obstacle
                        collision_detected = true;
                        hit_obstacle_id = obs_id;
                        phit = q_current;
                        d_at_hit = norm(q_current - q_goal);
                        min_distance = d_at_hit;
                        leave_point = q_current;
                        circumnavigation_distance = 0;
                        state = 'circumnavigating';
                        break;
                    end
                end
                
                if ~collision_detected
                    q_current = q_new;
                    path = [path; q_current];
                end
                
            case 'circumnavigating'
                % First lap: circumnavigate and find minimum distance point
                obs = obstacles{hit_obstacle_id};
                u_tangent = computeTangentVectorToPolygon(q_current, obs);
                
                % Move along obstacle boundary
                q_next = q_current + step_size * u_tangent;
                circumnavigation_distance = circumnavigation_distance + step_size;
                
                % Update minimum distance and leave point
                d_to_goal_now = norm(q_next - q_goal);
                if d_to_goal_now < min_distance
                    min_distance = d_to_goal_now;
                    leave_point = q_next;
                end
                
                % Check if completed first lap (back near phit)
                d_to_phit = norm(q_next - phit);
                if circumnavigation_distance > 5.0 && d_to_phit < 1.5
                    % First lap complete, switch to second lap
                    first_lap_distance = circumnavigation_distance;
                    circumnavigation_distance = 0;
                    state = 'second_lap';
                end
                
                q_current = q_next;
                path = [path; q_current];
                
            case 'second_lap'
                % Second lap: move from current position to leave_point
                d_to_leave = norm(q_current - leave_point);
                
                if d_to_leave < 0.5
                    % Reached leave point, now move toward goal
                    q_new = q_current + step_size * dir_to_goal;
                    obs = obstacles{hit_obstacle_id};
                    [d_to_obs, ~, ~] = computeDistancePointToPolygon(q_new, obs);
                    
                    % If far enough from obstacle, return to moving_to_goal
                    if d_to_obs > hit_threshold + 0.3
                        state = 'moving_to_goal';
                        q_current = q_new;
                    else
                        % Still near obstacle, continue tangent motion
                        u_tangent = computeTangentVectorToPolygon(q_new, obs);
                        q_current = q_new;
                    end
                else
                    % Move toward leave point using tangent
                    obs = obstacles{hit_obstacle_id};
                    u_tangent = computeTangentVectorToPolygon(q_current, obs);
                    q_next = q_current + step_size * u_tangent;
                    
                    % Also track progress toward leave_point
                    d_old = norm(q_current - leave_point);
                    d_new = norm(q_next - leave_point);
                    
                    % If getting farther from leave_point, try direct path
                    if d_new > d_old
                        dir_to_leave = (leave_point - q_current) / d_old;
                        q_next = q_current + step_size * dir_to_leave;
                    end
                    
                    q_current = q_next;
                end
                
                path = [path; q_current];
        end
    end
    
    % Max iterations reached
    status = 'failure';
end
