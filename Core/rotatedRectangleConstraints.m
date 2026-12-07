function cbox = rotatedRectangleConstraints(X, rect, eps_t)
%     Extract rectangle vertices
    x1 = rect(1,1); y1 = rect(1,2);
    x2 = rect(2,1); y2 = rect(2,2);
    x3 = rect(3,1); y3 = rect(3,2);
    x4 = rect(4,1); y4 = rect(4,2);

    % Compute normal vectors for each edge (pointing inward)
    n1 = [-(y2 - y1) (x2 - x1)]; % Normal for edge 1-2
    n2 = [-(y3 - y2) (x3 - x2)]; % Normal for edge 2-3
    n3 = [-(y4 - y3) (x4 - x3)]; % Normal for edge 3-4
    n4 = [-(y1 - y4) (x1 - x4)]; % Normal for edge 4-1

    % Ensure the point lies on the correct side of each edge
    cbox = [
        (n1 * ([X(:,1) - x1 X(:,2) - y1])' + eps_t)'; % Constraint for edge 1-2
        (n2 * ([X(:,1) - x2 X(:,2) - y2])' + eps_t)'; % Constraint for edge 2-3
        (n3 * ([X(:,1) - x3 X(:,2) - y3])' + eps_t)'; % Constraint for edge 3-4
        (n4 * ([X(:,1) - x4 X(:,2) - y4])' + eps_t)'; % Constraint for edge 4-1
    ];
end
