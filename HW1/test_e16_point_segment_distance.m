% Test suite for computeDistancePointToSegment function
% Tests various cases to verify algorithm robustness

clear all; close all;

% Change to script directory and add to path
script_path = fileparts(mfilename('fullpath'));
cd(script_path);
addpath(pwd);

% Diagnostic: Show current directory and list .m files
fprintf('Current directory: %s\n', pwd);
fprintf('Files in directory:\n');
files = dir('*.m');
for i = 1:length(files)
    fprintf('  %s\n', files(i).name);
end
fprintf('\n');

fprintf('========================================\n');
fprintf('   Point-Segment Distance Algorithm Test\n');
fprintf('========================================\n\n');

test_count = 0;
pass_count = 0;

% Test Case 1: Closest point strictly inside segment
fprintf('Test 1: Closest point inside segment\n');
test_count = test_count + 1;
p1 = [1, 10]; p2 = [4, 2]; q = [2, 5];
[d, w] = computeDistancePointToSegment(q, p1, p2);
if w == 0 && d > 0
    fprintf('  ✓ PASS: w=%d, d=%.4f\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected w=0, got w=%d\n', w);
end

% Test Case 2: Closest point is p1
fprintf('\nTest 2: Closest point is p1 (endpoint)\n');
test_count = test_count + 1;
p1 = [0, 0]; p2 = [4, 0]; q = [-2, 3];
[d, w] = computeDistancePointToSegment(q, p1, p2);
expected_d = norm(q - p1);
if w == 1 && abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.4f (distance to p1)\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected w=1, got w=%d\n', w);
end

% Test Case 3: Closest point is p2
fprintf('\nTest 3: Closest point is p2 (endpoint)\n');
test_count = test_count + 1;
p1 = [0, 0]; p2 = [4, 0]; q = [6, 2];
[d, w] = computeDistancePointToSegment(q, p1, p2);
expected_d = norm(q - p2);
if w == 2 && abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.4f (distance to p2)\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected w=2, got w=%d\n', w);
end

% Test Case 4: Point exactly on segment
fprintf('\nTest 4: Point exactly on segment\n');
test_count = test_count + 1;
p1 = [0, 0]; p2 = [4, 4]; q = [2, 2];
[d, w] = computeDistancePointToSegment(q, p1, p2);
if w == 0 && d < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.2e (point on segment)\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Point should be on segment, d=%.4f\n', d);
end

% Test Case 5: Horizontal segment
fprintf('\nTest 5: Horizontal segment\n');
test_count = test_count + 1;
p1 = [0, 5]; p2 = [10, 5]; q = [5, 8];
[d, w] = computeDistancePointToSegment(q, p1, p2);
expected_d = 3;
if w == 0 && abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.4f (expected %.4f)\n', w, d, expected_d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d=%.4f, got d=%.4f\n', expected_d, d);
end

% Test Case 6: Vertical segment
fprintf('\nTest 6: Vertical segment\n');
test_count = test_count + 1;
p1 = [3, 0]; p2 = [3, 10]; q = [7, 5];
[d, w] = computeDistancePointToSegment(q, p1, p2);
expected_d = 4;
if w == 0 && abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.4f (expected %.4f)\n', w, d, expected_d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d=%.4f, got d=%.4f\n', expected_d, d);
end

% Test Case 7: 45-degree segment
fprintf('\nTest 7: 45-degree segment\n');
test_count = test_count + 1;
p1 = [0, 0]; p2 = [10, 10]; q = [10, 0];
[d, w] = computeDistancePointToSegment(q, p1, p2);
expected_d = sqrt(50); % perpendicular distance
if w == 0 && abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.4f (expected %.4f)\n', w, d, expected_d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected d=%.4f, got d=%.4f\n', expected_d, d);
end

% Test Case 8: Point far from segment
fprintf('\nTest 8: Point far from segment (should be to p1)\n');
test_count = test_count + 1;
p1 = [0, 0]; p2 = [10, 0]; q = [-100, 100];
[d, w] = computeDistancePointToSegment(q, p1, p2);
expected_d = norm(q - p1);
if w == 1 && abs(d - expected_d) < 1e-10
    fprintf('  ✓ PASS: w=%d, d=%.4f\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Expected w=1, got w=%d\n', w);
end

% Test Case 9: Very small segment
fprintf('\nTest 9: Very small segment\n');
test_count = test_count + 1;
p1 = [0, 0]; p2 = [0.001, 0.001]; q = [0.5, 0.5];
[d, w] = computeDistancePointToSegment(q, p1, p2);
if w >= 0 && w <= 2 && d > 0
    fprintf('  ✓ PASS: w=%d, d=%.4f (small segment handled)\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Unable to handle small segment\n');
end

% Test Case 10: Negative coordinates
fprintf('\nTest 10: Negative coordinates\n');
test_count = test_count + 1;
p1 = [-5, -5]; p2 = [5, 5]; q = [-3, 3];
[d, w] = computeDistancePointToSegment(q, p1, p2);
if w == 0 && d > 0
    fprintf('  ✓ PASS: w=%d, d=%.4f (negative coords)\n', w, d);
    pass_count = pass_count + 1;
else
    fprintf('  ✗ FAIL: Failed to handle negative coordinates\n');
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
