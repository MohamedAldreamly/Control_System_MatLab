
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
K = 0.01;     % Common motor constant

%%\ Frequency Response - P Controller Design

PM_target = 60;  % Desired Phase Margin (degrees)

% Calculate the required gain crossover frequency
a = 12*cotd(PM_target);

w_gc = (a + sqrt(a^2 + 4*20.02))/2;

% Calculate proportional gain from magnitude condition
K_P_FR = sqrt((20.02-w_gc^2)^2 + (12*w_gc)^2)/2;



%%\ Frequency Response - P Controller Validation

speed_data = out.speed_p_fr;

t = speed_data.Time;
y = speed_data.Data;

reference = 1;

info = stepinfo(y, t, y(end));

final_speed = y(end);
ess = abs(reference - final_speed)/reference * 100;

info
final_speed
ess



%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":10}
%---
