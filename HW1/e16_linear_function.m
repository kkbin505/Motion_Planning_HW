% Known points
p1 = [1, 10];
p2 = [4, 2];

[a, b, c] = getLineParameters(p1, p2);

% Test: Verify that p1 and p2 satisfy the line equation ax + by + c = 0
result1 = a * p1(1) + b * p1(2) + c;
result2 = a * p2(1) + b * p2(2) + c;
fprintf('Line equation: a=%.4f, b=%.4f, c=%.4f\n', a, b, c);
fprintf('p1 [%.1f, %.1f] verification: %.2e (should be ~0)\n', p1(1), p1(2), result1);
fprintf('p2 [%.1f, %.1f] verification: %.2e (should be ~0)\n', p2(1), p2(2), result2);

function [a, b, c] = getLineParameters(p1, p2)
    % Calculate line equation coefficients ax + by + c = 0
    p1 = p1(:);
    p2 = p2(:);
    
    v = p2 - p1;
    
    % Normal vector from 90-degree rotation
    n = [-v(2); v(1)];
    n = n / norm(n);
    
    a = n(1);
    b = n(2);
    c = -dot(n, p1);
end

