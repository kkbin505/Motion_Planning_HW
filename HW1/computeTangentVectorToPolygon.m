function u = computeTangentVectorToPolygon(q, polygon)
    % Compute unit-length tangent vector to polygon at point q
    %
    % Input:
    %   q: query point [x, y]
    %   polygon: polygon vertices as rows, each row is [x, y]
    %            vertices should be in counter-clockwise order
    %
    % Output:
    %   u: unit-length tangent vector (counter-clockwise direction)
    %
    % The tangent vector is defined as:
    %   - If q is closest to a segment: parallel to the segment
    %   - If q is closest to a vertex: tangent to circle centered at vertex through q
    %   - Always in counter-clockwise direction
    
    % Find closest point/segment on polygon
    [d, w, edge_id] = computeDistancePointToPolygon(q, polygon);
    
    n_vertices = size(polygon, 1);
    
    if w == 0
        % Case (i): Closest to a segment (interior of edge)
        p1 = polygon(edge_id, :);
        if edge_id == n_vertices
            p2 = polygon(1, :);  % Close the polygon
        else
            p2 = polygon(edge_id + 1, :);
        end
        
        % Segment direction (from p1 to p2, following counter-clockwise order)
        seg_dir = p2 - p1;
        u = seg_dir / norm(seg_dir);
        
    else
        % Case (ii): Closest to a vertex
        if w == 1
            % Closest to first vertex of edge_id
            vertex_id = edge_id;
        else  % w == 2
            % Closest to second vertex of edge_id
            if edge_id == n_vertices
                vertex_id = 1;
            else
                vertex_id = edge_id + 1;
            end
        end
        
        v = polygon(vertex_id, :);
        
        % Radial vector from vertex to q
        r = q - v;
        r_norm = norm(r);
        
        if r_norm < 1e-10
            % q is essentially at the vertex, use direction to next vertex
            next_id = mod(vertex_id, n_vertices) + 1;
            u = polygon(next_id, :) - v;
            u = u / norm(u);
        else
            % Tangent perpendicular to radius, counter-clockwise
            % Rotate r by 90 degrees counter-clockwise: (x, y) -> (-y, x)
            u = [-r(2), r(1)];
            u = u / norm(u);
        end
    end
end
