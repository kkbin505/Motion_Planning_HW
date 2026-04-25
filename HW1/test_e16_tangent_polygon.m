% Test suite for computeTangentVectorToPolygon function
% Tests tangent vector computation at various locations relative to polygon

clear all; close all;

% Change to script directory and add to path
script_path = fileparts(mfilename('fullpath'));
cd(script_path);
addpath(pwd);

fprintf('========================================\n');
fprintf('   Tangent Vector to Polygon Test\n');
fprintf('========================================\n\n');

test_count = 0;
pass_count = 0;

% Test Case 1: Point outside, closest to horizontal segment
fprintf('Test 1: Point outside, closest to horizontal segment\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 10, 10; 0, 10];
q = [5, -2];  % Below segment [0,0]-[10,0]
u = computeTangentVectorToPolygon(q, polygon);
% Expected: tangent parallel to bottom segment, pointing right [1, 0]
expected_u = [1, 0];
if abs(u(1) - expected_u(1)) < 1e-10 && abs(u(2) - expected_u(2)) < 1e-10
    fprintf('  ✓ PASS: u = [%.4f, %.4f] (expected [1, 0])\n', u(1), u(2));
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: u = [%.4f, %.4f], expected [1, 0]\n', u(1), u(2));
end

% Test Case 2: Point outside, closest to vertical segment
fprintf('\nTest 2: Point outside, closest to vertical segment\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 10, 10; 0, 10];
q = [12, 5];  % Right of segment [10,0]-[10,10]
u = computeTangentVectorToPolygon(q, polygon);
% Expected: tangent parallel to right segment, pointing up [0, 1]
expected_u = [0, 1];
if abs(u(1) - expected_u(1)) < 1e-10 && abs(u(2) - expected_u(2)) < 1e-10
    fprintf('  ✓ PASS: u = [%.4f, %.4f] (expected [0, 1])\n', u(1), u(2));
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: u = [%.4f, %.4f], expected [0, 1]\n', u(1), u(2));
end

% Test Case 3: Point outside, closest to vertex (corner)
fprintf('\nTest 3: Point outside, closest to vertex\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 10, 10; 0, 10];
q = [12, -2];  % Outside bottom-right corner [10, 0]
u = computeTangentVectorToPolygon(q, polygon);
% Radial vector: [12-10, -2-0] = [2, -2]
% Tangent (90 deg CCW): [2, 2] (normalized)
expected_u = [2, 2] / norm([2, 2]);
if abs(u(1) - expected_u(1)) < 1e-10 && abs(u(2) - expected_u(2)) < 1e-10
    fprintf('  ✓ PASS: u = [%.4f, %.4f]\n', u(1), u(2));
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: u = [%.4f, %.4f], expected [%.4f, %.4f]\n', u(1), u(2), expected_u(1), expected_u(2));
end

% Test Case 4: Triangle - point outside at vertex
fprintf('\nTest 4: Triangle, point outside closest to vertex\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 5, 8];
q = [11, -1];  % Outside bottom-right vertex [10, 0]
u = computeTangentVectorToPolygon(q, polygon);
% Radial: [11-10, -1-0] = [1, -1]
% Tangent (90 deg CCW): [1, 1] (normalized)
expected_u = [1, 1] / norm([1, 1]);
if abs(u(1) - expected_u(1)) < 1e-10 && abs(u(2) - expected_u(2)) < 1e-10
    fprintf('  ✓ PASS: u = [%.4f, %.4f]\n', u(1), u(2));
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: u = [%.4f, %.4f], expected [%.4f, %.4f]\n', u(1), u(2), expected_u(1), expected_u(2));
end

% Test Case 5: Triangle - point outside closest to segment
fprintf('\nTest 5: Triangle, point outside closest to segment\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 5, 8];
q = [5, -3];  % Below bottom segment
u = computeTangentVectorToPolygon(q, polygon);
% Bottom segment from [0,0] to [10,0], direction [10, 0]
% Normalized: [1, 0]
expected_u = [1, 0];
if abs(u(1) - expected_u(1)) < 1e-10 && abs(u(2) - expected_u(2)) < 1e-10
    fprintf('  ✓ PASS: u = [%.4f, %.4f] (expected [1, 0])\n', u(1), u(2));
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: u = [%.4f, %.4f], expected [1, 0]\n', u(1), u(2));
end

% Test Case 6: Diagonal segment
fprintf('\nTest 6: Point outside, closest to diagonal segment\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 10; 10, 0];
q = [15, 15];  % Outside diagonal [0,0]-[10,10]
u = computeTangentVectorToPolygon(q, polygon);
% Segment direction [10, 10], normalized [1, 1]/sqrt(2)
expected_u = [1, 1] / norm([1, 1]);
if abs(u(1) - expected_u(1)) < 1e-10 && abs(u(2) - expected_u(2)) < 1e-10
    fprintf('  ✓ PASS: u = [%.4f, %.4f] (45 degree diagonal)\n', u(1), u(2));
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: u = [%.4f, %.4f], expected [%.4f, %.4f]\n', u(1), u(2), expected_u(1), expected_u(2));
end

% Test Case 7: Unit vector verification
fprintf('\nTest 7: Verify output is unit vector\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 10, 10; 0, 10];
test_points = {[5, -5], [15, 5], [12, 12], [3, -1]};
all_unit = true;
for i = 1:length(test_points)
    q = test_points{i};
    u = computeTangentVectorToPolygon(q, polygon);
    u_norm = norm(u);
    if abs(u_norm - 1.0) > 1e-10
        all_unit = false;
        fprintf('    Point [%.1f, %.1f]: norm = %.4f\n', q(1), q(2), u_norm);
    end
end
if all_unit
    fprintf('  ✓ PASS: All tangent vectors are unit length\n');
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Some vectors are not unit length\n');
end

% Summary
fprintf('\n========================================\n');
fprintf('Test Summary: %d/%d tests passed\n', pass_count, test_count);
fprintf('========================================\n');

if pass_count == test_count
    fprintf('✓ All tests PASSED!\n');
else
    fprintf('✗ Some tests FAILED\n');
end

% Visualization
fprintf('\n--- Visualization: Tangent Vectors Around Rectangle ---\n');
figure;
polygon = [0, 0; 10, 0; 10, 10; 0, 10];

% Draw polygon
plot([polygon(:,1); polygon(1,1)], [polygon(:,2); polygon(1,2)], 'b-', 'LineWidth', 2);
hold on;
plot(polygon(:,1), polygon(:,2), 'bo', 'MarkerSize', 8);

% Test points around polygon
angles = linspace(0, 2*pi, 12);
radius = 4;
center = [5, 5];  % Polygon center

for i = 1:length(angles)
    q = center + radius * [cos(angles(i)), sin(angles(i))];
    u = computeTangentVectorToPolygon(q, polygon);
    
    % Plot point
    plot(q(1), q(2), 'r*', 'MarkerSize', 10);
    
    % Plot tangent vector
    scale = 1.5;
    arrow_end = q + scale * u;
    arrow(q(1), q(2), arrow_end(1), arrow_end(2), 'Color', 'g', 'LineWidth', 1.5);
end

grid on;
axis equal;
xlim(-3, 13);
ylim(-3, 13);
xlabel('X');
ylabel('Y');
title('Tangent Vectors to Rectangle Polygon');
legend('Polygon', 'Vertices', 'Query Points', 'Tangent Vectors');

% Helper function to draw arrows
function arrow(x1, y1, x2, y2, varargin)
    h = quiver(x1, y1, x2-x1, y2-y1, 'filled', varargin{:});
    h.AutoScaleFactor = 0.3;
end
