clear;
% DC Motor Parameters
J = 0.01; b = 0.1; K = 0.01;
Kt = K; Ke = K;
R = 1; L = 0.5;

% Original PID Controller
Kp_PID = 102.49;
Ki_PID = 312.5;
Kd_PID = 10.5;
N_PID = 100;

% t = out.speed_simscape_pid.Time;
% y = out.speed_simscape_pid.Data;
% 
% info = stepinfo(y,t,y(end));
% final_speed = y(end);
% ess = abs(1-final_speed)*100;
% 
% info
% final_speed
% ess


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
