clear; clc; close all;

%% Variabili simboliche (algebriche, niente funzioni del tempo)
syms x y z tx ty tz real
syms dx dy dz dtx dty dtz real
syms ddx ddy ddz ddtx ddty ddtz real
syms m g beta Ixx Iyy Izz real
syms k b l w0 w1 w2 w3 real

q   = [x;  y;  z;  tx;  ty;  tz];
dq  = [dx; dy; dz; dtx; dty; dtz];
ddq = [ddx; ddy; ddz; ddtx; ddty; ddtz];

%% Cinematica
W = [1,  0,        -sin(ty);
     0,  cos(tx),   sin(tx)*cos(ty);
     0, -sin(tx),   cos(tx)*cos(ty)];

I = diag([Ixx, Iyy, Izz]);

v     = dq(1:3);
dth   = dq(4:6);
omega = W * dth;

%% Energie
T = 0.5*m*(v.'*v) + 0.5*(omega.'*I*omega);
V = m*g*z;
D = 0.5*beta*(dq.'*dq);

%% Eulero-Lagrange: d/dt(dT/ddq) - dT/dq + dV/dq + dD/ddq = Q
dT_ddq = jacobian(T, dq).';                       % 6x1
% derivata totale nel tempo con la regola della catena
ddt_dT_ddq = jacobian(dT_ddq, q)*dq + jacobian(dT_ddq, dq)*ddq;

EL = ddt_dT_ddq - jacobian(T, q).' + jacobian(V, q).' + jacobian(D, dq).';

%% Forze generalizzate
Tau_tot     = k*(w0^2 + w1^2 + w2^2 + w3^2);
Tau_theta_x = k*l*sqrt(2)*(-(w0^2 + w2^2) + (w3^2 + w1^2));
Tau_theta_y = k*l*sqrt(2)*(-(w2^2 + w1^2) + (w3^2 + w0^2));
Tau_theta_z = b*((w2^2 + w3^2) - (w0^2 + w1^2));

R = [cos(ty)*cos(tz), sin(tx)*sin(ty)*cos(tz) - cos(tx)*sin(tz), cos(tx)*sin(ty)*cos(tz) + sin(tx)*sin(tz);
     cos(ty)*sin(tz), sin(tx)*sin(ty)*sin(tz) + cos(tx)*cos(tz), cos(tx)*sin(ty)*sin(tz) - sin(tx)*cos(tz);
     -sin(ty),        sin(tx)*cos(ty),                            cos(tx)*cos(ty)];

Q = [R*[0; 0; Tau_tot];
     W.'*[Tau_theta_x; Tau_theta_y; Tau_theta_z]];

%% Forma M(q)*ddq = F
[M_sym, F_sym] = equationsToMatrix(EL == Q, ddq);

M_sym = simplify(M_sym);
F_sym = simplify(F_sym);

% blocco traslazionale: diagonale (m*I), blocco rotazionale: 3x3
ddq_trans = M_sym(1:3,1:3) \ F_sym(1:3);
ddq_rot   = simplify(M_sym(4:6,4:6) \ F_sym(4:6));

ddq_explicit = [ddq_trans; ddq_rot];

%% Generazione file
u      = [w0; w1; w2; w3];
params = [m; g; beta; Ixx; Iyy; Izz; k; b; l];

matlabFunction(ddq_explicit, ...
    'File', 'quadrotor_dynamics', ...
    'Vars', {q, dq, u, params}, ...
    'Optimize', true);