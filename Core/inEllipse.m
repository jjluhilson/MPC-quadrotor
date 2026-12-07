function ellipseConstraints = inEllipse(X, Y, Z, a, b, xc, yc, h, ellipseMargin, heightMargin)
    ellipseConstraints = 1 - ((X - xc)/a).^2 - ((Y - yc)/b).^2 + ellipseMargin;

    heightConstraints = 5 * (Z - h + heightMargin);
    ellipseConstraints = min(ellipseConstraints, heightConstraints);
end

