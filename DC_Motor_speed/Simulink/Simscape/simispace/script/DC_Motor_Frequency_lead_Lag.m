
% DC Motor
J = 0.01; b = 0.1; K = 0.01;
Kt = K; Ke = K;
R = 1; L = 0.5;

% Lead Controller
num_lead_ll = [0.127268 1];
den_lead_ll = [0.078575 1];

% Lag Controller
num_lag_ll = 56.42824 * [1 0.9006];
den_lag_ll = [1 0.025512];



% t = out.speed_simscape_ll.Time;
% y = out.speed_simscape_ll.Data;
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
