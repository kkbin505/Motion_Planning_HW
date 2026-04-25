function [d, w, edge_id] = computeDistancePointToPolygon(q, polygon)
    % Compute distance from point q to a polygon
    % 
    % Input:
    %   q: query point [x, y]
    %   polygon: polygon vertices as rows, each row is [x, y]
    %            polygon is closed (first and last vertices connected)
    %
    % Output:
    %   d: minimum distance from q to the polygon
    %   w: indicator of closest point on the closest edge
    %      w = 0 if closest point is strictly inside the edge
    %      w = 1 if closest point is at the first vertex of the edge
    %      w = 2 if closest point is at the second vertex of the edge
    %   edge_id: index of the closest edge (1 to n_vertices)
    
    n_vertices = size(polygon, 1);
    
    if n_vertices < 2
        error('Polygon must have at least 2 vertices');
    end
    
    % Initialize minimum distance as infinity
    min_distance = inf;
    best_w = -1;
    best_edge_id = -1;
    
    % Check distance to each edge of the polygon
    for i = 1:n_vertices
        % Get current edge endpoints
        p1 = polygon(i, :);
        if i == n_vertices
            p2 = polygon(1, :);  % Close the polygon
        else
            p2 = polygon(i+1, :);
        end
        
        % Compute distance from q to this edge
        [d_edge, w_edge] = computeDistancePointToSegment(q, p1, p2);
        
        % Update minimum if this edge is closer
        if d_edge < min_distance
            min_distance = d_edge;
            best_w = w_edge;
            best_edge_id = i;
        end
    end
    
    d = min_distance;
    w = best_w;
    edge_id = best_edge_id;
end
