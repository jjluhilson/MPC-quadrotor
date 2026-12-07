function [cross1, cross2, cross3, cross4] = crossProducts(X, Y, rect, error_margin)
    x1 = rect(1,1);
    y1 = rect(1,2);
    x2 = rect(2,1);
    y2 = rect(2,2);
    x3 = rect(3,1);
    y3 = rect(3,2);
    x4 = rect(4,1);
    y4 = rect(4,2);
    cross1 = (x2 - x1)*(Y - y1) - (y2 - y1)*(X - x1) + error_margin;
    cross2 = (x3 - x2)*(Y - y2) - (y3 - y2)*(X - x2) + error_margin;
    cross3 = (x4 - x3)*(Y - y3) - (y4 - y3)*(X - x3) + error_margin;
    cross4 = (x1 - x4)*(Y - y4) - (y1 - y4)*(X - x4) + error_margin;
end

