clear; clc; close all;format long;
%
%% =============================
% Seleccionar perfil
%% =============================
Resolution = 4000;

[file,path] = uigetfile('*.csv');

Airfoil = readtable(fullfile(path,file));
Airfoil.Properties.VariableNames = {'X','Y'};

% convertir a metros
Airfoil.X = Airfoil.X/1000;
Airfoil.Y = Airfoil.Y/1000;

% propiedades del perfil
props = section_inertia(Airfoil.X,Airfoil.Y);

% Define hole profile (one template, replicated implicitly via positions)
hole.type = 'circle';
hole.dims = 0.005;   % radius [m]
hole.sign = -1;      % subtract

holesc = [-3, -2, 0, 3, 4] * 1e-3;   % centroid y-positions [m]
n = length(holesc);

profiles  = repmat(hole, n, 1);
positions = [zeros(n,1), holesc(:)];  % [cx=0, cy]

dI = section_inertia_composite(profiles, positions);
props.Ix = props.Ix + dI.Ix;   % dI.Ix is already negative (sign=-1)
%% =============================
% Propiedades estructurales
%% =============================

L = 0.127*2;                 % envergadura [m]
Lx = linspace(0,L,Resolution);
E = 2e11;            % modulo de Young aluminio [Pa]
%% Carga distribuida N/m (carga hacia abajo)

Px = repmat(-10000,1,Resolution);
%Px = 25 * Lx.^2 - 1000*Lx;

%% =============================
% Stringer definition
% Define each stringer as a profile + spanwise position (y along chord)
% Use section_inertia_composite convention
%% =============================

% --- Stringer cross-sections (same along full span) ---
st(1).type = 'rect'; st(1).dims = [0.003, 0.005]; st(1).sign = +1; % spar cap top
st(2).type = 'rect'; st(2).dims = [0.003, 0.005]; st(2).sign = +1; % spar cap bottom
st(3).type = 'circle'; st(3).dims = 0.002;         st(3).sign = +1; % leading edge rod
st(4).type = 'circle'; st(4).dims = 0.002;         st(4).sign = +1; % trailing edge rod

% --- Stringer centroid positions [cx, cy] relative to airfoil origin ---
% cy is the critical one for Ix (vertical offset from neutral axis)
stringer_pos = [
    0.30,  0.015;   % spar cap top    [m]
    0.30, -0.015;   % spar cap bottom [m]
    0.05,  0.000;   % LE rod
    0.90,  0.000;   % TE rod
];

% Compute stringer inertia (constant along span, no chord scaling yet)
I_str = section_inertia_composite(st, stringer_pos);

%% =============================
% Rib stations (custom, in meters along span)
%% =============================
rib_stations = [0, 0.05, 0.10, 0.15, 0.20, 0.254]; % [m] — edit freely

%% =============================
% Chord scaling along span
%% =============================
s_root = 0.02;
s_tip  = 0.02;
s = s_root + (s_tip - s_root) * (Lx / L);

%% =============================
% Build Ix_dist with skin + stringers
%% =============================
% Skin (airfoil profile) scales as s^4 — same as before
Ix_skin = props.Ix * s.^4;

% Stringers scale with chord^4 too (their positions scale with chord)
% cy_stringer -> cy_stringer * (s/s_root), so I_parallel ~ cy^2*A scales as s^2
% and I_centroidal scales as s^4 → conservative: use s^4 for full term
Ix_str_dist = I_str.Ix * (s / s_root).^4;

% Rib contribution: Dirac-like — add rib inertia only at rib stations
% Implemented as a narrow Gaussian smeared over ~1 element width
Ix_rib_dist = zeros(1, Resolution);
dx = Lx(2) - Lx(1);   % element spacing

for k = 1:length(rib_stations)
    xr  = rib_stations(k);
    % Gaussian kernel width = 2*dx (keeps energy localised to ~1 cell)
    sigma = 2 * dx;
    kernel = exp(-0.5 * ((Lx - xr) / sigma).^2);
    kernel = kernel / (sum(kernel) * dx);   % normalise to unit integral [1/m]
    % props.Ix scaled at local chord — rib is one airfoil cross-section thick
    I_rib_station = props.Ix * (s(round(xr/dx)+1) / s_root)^4;
    % Convert point inertia [m^4] to distributed [m^4/m] via kernel
    Ix_rib_dist = Ix_rib_dist + I_rib_station * kernel;
end

% Total distributed inertia
Ix_dist = Ix_skin + Ix_str_dist + Ix_rib_dist;

% Rigidez
EIx = E .* Ix_dist;
%% =============================
% SOLVE
Beam1 = Beamsolve(Px,EIx,Lx);
%% =============================
% PLOTS
Beamplot(Beam1);