function [Beam] = Beamsolve(Px,EIx,Lx)

arguments (Input)
    Px   (:,1) double
    EIx  (:,1) double
    Lx   (:,1) double
end

arguments (Output)
    Beam
end

% Asegurar vectores columna
Px  = Px(:);
EIx = EIx(:);
Lx  = Lx(:);

n = length(Lx);

%% =============================
% Paso 1: Cortante y Momento (esto sí es correcto)
%% =============================

Vx = flip(cumtrapz(flip(Lx),flip(Px)));   % V(L)=0
Mx = flip(cumtrapz(flip(Lx),flip(Vx)));   % M(L)=0

%% =============================
% Paso 2: Resolver pendiente y deflexión correctamente
% usando integración consistente con EI(x)
%% =============================

% Inicialización
theta = zeros(n,1);   % pendiente
Dx    = zeros(n,1);   % deflexión

% Integración progresiva (tipo método de Euler mejorado)
for i = 2:n
    dx = Lx(i) - Lx(i-1);
    
    % Curvatura local
    k1 = Mx(i-1)/EIx(i-1);
    k2 = Mx(i)/EIx(i);
    
    % Integración trapezoidal de la curvatura → pendiente
    theta(i) = theta(i-1) + 0.5*(k1 + k2)*dx;
    
    % Integración trapezoidal de la pendiente → deflexión
    Dx(i) = Dx(i-1) + 0.5*(theta(i-1) + theta(i))*dx;
end

% Condiciones de frontera en la raíz
theta = theta - theta(1);
Dx    = Dx - Dx(1);

%% =============================
% Curvatura (para salida)
%% =============================
Cx = Mx ./ EIx;

%% =============================
% Output
%% =============================

Beam.Length        = Lx;
Beam.Load          = Px;
Beam.ShearForce    = Vx;
Beam.BendingMoment = Mx;
Beam.Curvature     = Cx;
Beam.Slope         = theta;
Beam.Deflection    = Dx;

end