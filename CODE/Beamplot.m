function Beamplot(Beam)
%   Detailed explanation goes here
arguments (Input)
    Beam;
end

arguments (Output)
end

figure;
tiledlayout(3,2);
nexttile
plot(Beam.Length,Beam.Load,'LineWidth',2)
xlabel('Span [m]')
ylabel('Load q(x) [N/m]')
grid on

nexttile
plot(Beam.Length,Beam.ShearForce,'LineWidth',2)
xlabel('Span [m]')
ylabel('Shear Force [N]')
grid on

nexttile
plot(Beam.Length,Beam.BendingMoment,'LineWidth',2)
xlabel('Span [m]')
ylabel('Bending Moment [Nm]')
grid on

nexttile
plot(Beam.Length,Beam.Curvature,'LineWidth',2)
xlabel('Span [m]')
ylabel('Curvature')
grid on

nexttile
plot(Beam.Length,Beam.Slope,'LineWidth',2)
xlabel('Span [m]')
ylabel('Slope')
grid on

nexttile
plot(Beam.Length,Beam.Deflection,'LineWidth',2)
xlabel('Span [m]')
ylabel('Deflection [m]')
grid on
end