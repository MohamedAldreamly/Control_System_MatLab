%%\ DC Motor Physical Parameters
% Electrical Parameters
R = 1;        % Armature Resistance (Ohm)
L = 0.5;      % Armature Inductance (H)

% Mechanical Parameters
J = 0.01;     % Rotor Inertia (kg.m^2)
b = 0.1;      % Viscous Damping (N.m.s/rad)

% Electromechanical Parameters
Kt = 0.01;    % Torque Constant (N.m/A)
Ke = 0.01;    % Back EMF Constant (V.s/rad)

% Common constant used in the original Simulink model
K = 0.01;

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
