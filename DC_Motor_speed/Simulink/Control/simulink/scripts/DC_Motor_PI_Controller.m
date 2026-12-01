
clc; clear; close all;

% DC Motor Parameters
J = 0.01;
b = 0.1;
K = 0.01;
Kt = K;
Ke = K;
R = 1;
L = 0.5;

% PI Controller
Kp_PI = 13.99;
Ki_PI = 32;
Kd_PI = 0;


% num_PI = [Kp_PI Ki_PI];
% den_PI = [1 0];
% 
% 
% t = out.speed_pi.Time;
% y = out.speed_pi.Data;
% 
% info = stepinfo(y,t,1);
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
