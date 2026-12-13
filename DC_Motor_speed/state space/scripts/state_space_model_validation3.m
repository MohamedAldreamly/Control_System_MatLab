    
%% State Feedback with Integral Action

% Augmented System
Aa = [A zeros(2,1);
    -C 0];

Ba = [B; 0];

% Desired Poles
P_desired = [-2.8+2.8566i;
    -2.8-2.8566i;
    -14];

% Controller Gains
K_aug = place(Aa,Ba,P_desired);

K = K_aug(1:2)
Ki = -K_aug(3)

% Closed-Loop System
Acl = [A-B*K B*Ki;
    -C    0];

Bcl = [0;0;1];
Ccl = [C 0];
Dcl = 0;

sys_CL = ss(Acl,Bcl,Ccl,Dcl);

%% Controller Results
CL_Poles = eig(Acl)
G_CL = tf(sys_CL)
CL_Stable = isstable(sys_CL)

%% Performance
t = (0:0.001:10)';
y = step(sys_CL,t);

CL_Performance = stepinfo(y,t,1)

CL_Final_Speed = dcgain(sys_CL)

Reference_Speed = 1;
CL_Error_Percent = abs(1-CL_Final_Speed)*100
