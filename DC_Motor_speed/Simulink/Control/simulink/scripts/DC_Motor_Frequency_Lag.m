
%%\ Frequency Response - Lag Compensator

% DC Motor parameters remain unchanged
J = 0.01;
b = 0.1;
Kt = 0.01;
Ke = 0.01;
K = 0.01;
R = 1;
L = 0.5;

% Frequency Response Lag Design
K_Lag_FR = 29.046492;
z_Lag_FR = 1.361040;
p_Lag_FR = 0.0198462;

% Transfer Function coefficients
num_Lag_FR = K_Lag_FR * [1 z_Lag_FR];
den_Lag_FR = [1 p_Lag_FR];

% Controller Transfer Function
C_Lag_FR = tf(num_Lag_FR, den_Lag_FR);

disp('Frequency Response Lag Controller:') %[output:90743d8b]
C_Lag_FR %[output:073d0012]


%%\ Frequency Response - lag Controller Validation

speed_data = out.speed_lag_fr;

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
%   data: {"layout":"onright"}
%---
%[output:90743d8b]
%   data: {"dataType":"text","outputData":{"text":"Frequency Response Lag Controller:\n","truncated":false}}
%---
%[output:073d0012]
%   data: {"dataType":"textualVariable","outputData":{"name":"C_Lag_FR","value":"  29.05 s + 39.53\n  ---------------\n    s + 0.01985\n \nContinuous-time transfer function.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 78 117 109 101 114 97 116 111 114 58 32 123 91 50 57 46 48 52 54 53 32 51 57 46 53 51 51 52 93 125 10 32 32 32 32 32 68 101 110 111 109 105 110 97 116 111 114 58 32 123 91 49 32 48 46 48 49 57 56 93 125 10 32 32 32 32 32 32 32 32 86 97 114 105 97 98 108 101 58 32 39 115 39 10 32 32 32 32 32 32 32 32 32 73 79 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>"}}
%---
