function height = valleyHeight(X,Y,cursor,p)
%VALLEYHEIGHT Evaluate the same Gaussian for the mesh and motor centres.
% The continuous minimum at the cursor is 1-depth, even between blocks.
distanceSquared = (X-cursor(1)).^2 + (Y-cursor(2)).^2;
height = 1 - p.depth * exp(-distanceSquared/(2*p.radius^2));
end
