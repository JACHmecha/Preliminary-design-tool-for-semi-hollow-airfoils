function props = section_inertia(X,Y)

X = X(:);
Y = Y(:);

% Cerrar contorno
if X(1)~=X(end) || Y(1)~=Y(end)
    X(end+1)=X(1);
    Y(end+1)=Y(1);
end

% Centrado para estabilidad numérica
X = X - mean(X);
Y = Y - mean(Y);

n = length(X)-1;

A=0; Cx=0; Cy=0;
Ix0=0; Iy0=0; Ixy0=0;

for i=1:n

    xi=X(i); yi=Y(i);
    xi1=X(i+1); yi1=Y(i+1);

    cross = xi*yi1-xi1*yi;

    A = A + cross;

    Cx = Cx + (xi+xi1)*cross;
    Cy = Cy + (yi+yi1)*cross;

    Ix0 = Ix0 + (yi^2+yi*yi1+yi1^2)*cross;
    Iy0 = Iy0 + (xi^2+xi*xi1+xi1^2)*cross;

    Ixy0 = Ixy0 + (xi*yi1+2*xi*yi+2*xi1*yi1+xi1*yi)*cross;

end

sgn = sign(A);
A = abs(A)/2;

Cx = Cx/(6*sgn*A);
Cy = Cy/(6*sgn*A);

Ix = sgn*(Ix0/12) - A*Cy^2;
Iy = sgn*(Iy0/12) - A*Cx^2;
Ixy = sgn*(Ixy0/24) - A*Cx*Cy;

props.Area = A;
props.Cx = Cx;
props.Cy = Cy;
props.Ix = Ix;
props.Iy = Iy;
props.Ixy = Ixy;

end