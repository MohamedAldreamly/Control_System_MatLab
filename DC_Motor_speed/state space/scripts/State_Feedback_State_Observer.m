
%% DC Motor - State Feedback + State Observer
clc;
clear;

%% 1. Original System
J = 0.01;
b = 0.1;
Kt = 0.01;
Ke = 0.01;
R = 1;
L = 0.5;

A = [-R/L  -Ke/L;
    Kt/J -b/J];

B = [1/L; 0];
C = [0 1];
D = 0;

%% 2. Original Characteristic Polynomial
P = poly(A);

alpha1 = P(2);
alpha2 = P(3);

M = [1 alpha1;
    0 1];

%% 3. State Feedback Controller Design

% Desired Controller Poles
Pc = [1 5.6 16];

% Controllability Matrix
Mc = ctrb(A,B);

if rank(Mc) ~= 2
    error('System is not controllable');
end

% Canonical Transformation
Tc = Mc*M;

% Canonical Controller Gain
K_canonical = [Pc(2)-alpha1, ...
    Pc(3)-alpha2];

% Original Coordinates
K = K_canonical / Tc;

%% 4. State Observer Design

% Desired Observer Poles
Observer_Poles = [-14+2.8566i;
    -14-2.8566i];

Pe = real(poly(Observer_Poles));

% Observability Matrix
Mo = obsv(A,C);

if rank(Mo) ~= 2
    error('System is not observable');
end

% Canonical Transformation
To = M'*Mo;

% Canonical Observer Gain
KE_canonical = [Pe(2)-alpha1;
    Pe(3)-alpha2];

% Original Coordinates
KE = To \ KE_canonical;

%% 5. Observer Error Matrix
Ae = A-KE*C;

%% 6. Display Results
K
KE

Controller_Poles = eig(A-B*K)
Observer_Poles_Actual = eig(Ae)

Controller_Stable = all(real(Controller_Poles)<0)
Observer_Stable = all(real(Observer_Poles_Actual)<0)
