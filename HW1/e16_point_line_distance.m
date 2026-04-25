// e16_point_line_distance.m

% Known points
p1 = [1, 10];
p2 = [4, 2];
q = [2, 5];

// vector p1p2
v_p1p2 = [p2 - p1];
v_qp1 = [q - p1];

cp=cross(v_p1p2,v_qp1);
distance = norm(cp) / norm(v_p1p2);
fprintf('Distance from point q to line p1p2: %.4f\n', distance);
