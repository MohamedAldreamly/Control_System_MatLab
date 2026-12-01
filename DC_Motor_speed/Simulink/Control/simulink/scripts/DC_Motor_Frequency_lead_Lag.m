clc; clear; close all;

% DC Motor Parameters
J = 0.01;
b = 0.1;
K = 0.01;
Kt = K;
Ke = K;
R = 1;
L = 0.5;

% Frequency Response - Lead-Lag
num_lag_ll  = 56.42824 * [1 0.9006];
den_lag_ll  = [1 0.025512];

num_lead_ll = [0.127268 1];
den_lead_ll = [0.078575 1];

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
