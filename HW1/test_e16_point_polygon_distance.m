% Test suite for computeDistancePointToPolygon function
% Tests point-to-polygon distance calculation

clear all; close all;

% Change to script directory and add to path
script_path = fileparts(mfilename('fullpath'));
cd(script_path);
addpath(pwd);

fprintf('========================================\n');
fprintf('   Point-Polygon Distance Algorithm Test\n');
fprintf('========================================\n\n');

test_count = 0;
pass_count = 0;

% Test Case 1: Square polygon - point inside
fprintf('Test 1: Point inside square polygon\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 10, 10; 0, 10];
q = [5, 5];
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
% For a point inside the square, distance should be positive (to nearest edge)
if d > 0 && d < 6  % Max distance inside 5*5 square
    fprintf('  ✓ PASS: d=%.4f, closest edge=%d\n', d, edge_id);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Unexpected distance %.4f\n', d);
end

% Test Case 2: Triangle polygon - point at vertex
fprintf('\nTest 2: Point exactly at polygon vertex\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 5, 10];
q = [0, 0];  % At first vertex
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
if abs(d) < 1e-10
    fprintf('  ✓ PASS: d=%.2e (point at vertex)\n', d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d≈0, got d=%.4f\n', d);
end

% Test Case 3: Triangle polygon - point on edge
fprintf('\nTest 3: Point exactly on polygon edge\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 5, 10];
q = [5, 0];  % On edge from [0,0] to [10,0]
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
if abs(d) < 1e-10 && w == 0
    fprintf('  ✓ PASS: d=%.2e, on edge %d (middle of edge)\n', d, edge_id);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d≈0 and w=0, got d=%.4f, w=%d\n', d, w);
end

% Test Case 4: Rectangle - point outside, closest to edge
fprintf('\nTest 4: Point outside rectangle, closest to edge\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 10, 5; 0, 5];
q = [5, -2];  % Below the rectangle
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
expected_d = 2;  % Distance to bottom edge
if abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: d=%.4f (expected %.4f), closest edge=%d\n', d, expected_d, edge_id);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d=%.4f, got d=%.4f\n', expected_d, d);
end

% Test Case 5: Pentagon - point far outside
fprintf('\nTest 5: Point far outside polygon\n');
test_count = test_count + 1;
polygon = [1, 1; 5, 1; 5, 5; 3, 8; 1, 5];
q = [20, 20];
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
if d > 10  % Point is far away
    fprintf('  ✓ PASS: d=%.4f (far from polygon), closest edge=%d\n', d, edge_id);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Distance seems too small: %.4f\n', d);
end

% Test Case 6: Hexagon - point closest to vertex
fprintf('\nTest 6: Point closest to polygon vertex\n');
test_count = test_count + 1;
% Regular hexagon centered at origin
angles = linspace(0, 2*pi, 7);
x = cos(angles(1:6)) * 5;
y = sin(angles(1:6)) * 5;
polygon = [x', y'];
q = [6, 0];  % Close to vertex at (5, 0)
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
if d > 0 && d < 2
    fprintf('  ✓ PASS: d=%.4f, closest edge=%d\n', d, edge_id);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Unexpected distance: %.4f\n', d);
end

% Test Case 7: Triangle - point outside, closest to corner
fprintf('\nTest 7: Point outside triangle, closest to corner\n');
test_count = test_count + 1;
polygon = [0, 0; 10, 0; 5, 8];
q = [11, -1];
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
% Point is closest to bottom-right vertex [10, 0]
expected_d = sqrt((11-10)^2 + (-1-0)^2);
if abs(d - expected_d) < 1e-8
    fprintf('  ✓ PASS: d=%.4f (expected %.4f), edge=%d\n', d, expected_d, edge_id);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d=%.4f, got d=%.4f\n', expected_d, d);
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
fprintf('\n--- Visualization Example ---\n');
polygon = [0, 0; 10, 0; 10, 10; 0, 10];
q = [3, 12];
[d, w, edge_id] = computeDistancePointToPolygon(q, polygon);

figure;
% Plot polygon
plot([polygon(:,1); polygon(1,1)], [polygon(:,2); polygon(1,2)], 'b-', 'LineWidth', 2);
hold on;
% Plot query point
plot(q(1), q(2), 'r*', 'MarkerSize', 15);
% Plot vertices
plot(polygon(:,1), polygon(:,2), 'bo', 'MarkerSize', 8);
% Add labels
text(q(1)+0.3, q(2)+0.3, sprintf('q (d=%.2f)', d), 'FontSize', 10);
text(polygon(edge_id,1)+0.3, polygon(edge_id,2)+0.3, sprintf('Edge %d', edge_id), 'FontSize', 9);
grid on;
axis equal;
xlabel('X');
ylabel('Y');
title(sprintf('Point-Polygon Distance: d=%.4f, edge=%d, w=%d', d, edge_id, w));
legend('Polygon', 'Query Point', 'Vertices');
