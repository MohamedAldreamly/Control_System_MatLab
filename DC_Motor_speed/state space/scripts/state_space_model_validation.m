
%% Original DC Motor - Open Loop
clc;

% Motor Parameters
J = 0.01
b = 0.1
Kt = 0.01
Ke = 0.01
R = 1
L = 0.5

% State-Space Matrices
A = [-2 -0.02; 1 -10]
B = [2; 0]
C = [0 1]
D = 0

% Original System
sys = ss(A,B,C,D)
ٌ
% Transfer Function
G = tf(sys)

% System Characteristics
Poles = pole(sys)
Zeros = zero(sys)
Natural_Frequency_and_Damping = damp(sys)
DC_Gain = dcgain(sys)
Stable = isstable(sys)

% Simulink Output
t = out.speed_ss.Time(:);
y = out.speed_ss.Data(:);

% Actual Output
Final_Speed = y(end)

% Performance
Performance = stepinfo(y,t,y(end))

% Speed Target Comparison (1 rad/s)
Desired_Speed = 1
Error = abs(Desired_Speed - Final_Speed)
Error_Percent = Error / Desired_Speed * 100
