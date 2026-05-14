function I_total = section_inertia_composite(profiles, positions)
% SECTION_INERTIA_COMPOSITE  Computes total second moment of area using
%                             the parallel axis theorem for multiple
%                             sub-profiles (circular or rectangular).
%
% INPUT:
%   profiles  - struct array, each element has fields:
%                 .type   : 'circle' or 'rect'
%                 .dims   : [radius] for circle
%                           [width, height] for rect
%                 .sign   : +1 to ADD, -1 to SUBTRACT (e.g. holes)
%
%   positions - Nx2 matrix [cx, cy] — centroid of each profile
%               relative to the reference origin (same units as dims)
%
% OUTPUT:
%   I_total   - struct with fields .Ix, .Iy, .Ixy (about origin)
%
% EXAMPLE (your hole case):
%   p(1).type = 'circle'; p(1).dims = 0.005; p(1).sign = -1;
%   pos = [-3; -2; 0; 3; 4] * 1e-3;   % convert mm -> m if needed
%   I = section_inertia_composite(p, [zeros(5,1), pos]);
%   % returns I.Ix to subtract from props.Ix

    n = length(profiles);
    assert(size(positions,1) == n, ...
        'Number of profiles (%d) must match number of positions (%d).', ...
        n, size(positions,1));

    I_total.Ix  = 0;
    I_total.Iy  = 0;
    I_total.Ixy = 0;

    for k = 1:n
        p   = profiles(k);
        cx  = positions(k,1);
        cy  = positions(k,2);
        sgn = p.sign;

        switch lower(p.type)

            case 'circle'
                r  = p.dims(1);
                A  = pi * r^2;
                Ic = 0.25 * pi * r^4;   % about own centroid (Ix = Iy)
                % parallel axis theorem
                Ix_k  = Ic + A * cy^2;
                Iy_k  = Ic + A * cx^2;
                Ixy_k = 0  + A * cx * cy;   % circle centroidal Ixy = 0

            case 'rect'
                w  = p.dims(1);   % width  (along x)
                h  = p.dims(2);   % height (along y)
                A  = w * h;
                Ic_x = (1/12) * w * h^3;
                Ic_y = (1/12) * h * w^3;
                % parallel axis theorem
                Ix_k  = Ic_x + A * cy^2;
                Iy_k  = Ic_y + A * cx^2;
                Ixy_k = 0    + A * cx * cy;   % centroidal Ixy = 0 for rect

            otherwise
                error('Unknown profile type "%s". Use ''circle'' or ''rect''.', p.type);
        end

        I_total.Ix  = I_total.Ix  + sgn * Ix_k;
        I_total.Iy  = I_total.Iy  + sgn * Iy_k;
        I_total.Ixy = I_total.Ixy + sgn * Ixy_k;
    end
end