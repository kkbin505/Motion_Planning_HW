
function [d, w] = computeDistancePointToSegment(q, p1, p2)
    v = p2 - p1;
    wx = q - p1;
    c1 = v(1)*wx(1) + v(2)*wx(2);
    c2 = v(1)*v(1) + v(2)*v(2);
    t = c1 / c2;
    if t < 0
        d = norm(q - p1);
        w = 1;
    elseif t > 1
        d = norm(q - p2);
        w = 2;
    else
        d = norm(q - (p1 + t * v));
        w = 0;
    end
end