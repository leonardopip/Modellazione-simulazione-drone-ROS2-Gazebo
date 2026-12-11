clear all; close all; clc

m = 1.5; g = 9.8; beta = 0.05;
Ixx = 0.035; Iyy = 0.07; Izz = 0.098;
k = 8.55e-6; b = 1.37e-7; A= 0.22; B = 0.13;
par = [m;g;beta;Ixx;Iyy;Izz;k;b;A;B];
I = diag([Ixx,Iyy,Izz]);

S = load("linearizzazioni/Plant_linearizzation.mat");
G = S.Plant(:,:);                  % t = 40
[A,B,C,D] = ssdata(G);

Gp = ss(A,B,C,D);

S2 = load("linearizzazioni/Attitude_linearizzation.mat");
Gatt = S2.Attitude_controller;
[Ar,Br,Cr,Dr] = ssdata(Gatt);
Gatt = ss(Ar,Br,Cr,Dr);

S3 = load("linearizzazioni/Trajectory_linearizzation.mat");
Gtraj = S3.Trajectory_controller;
[At, Bt, Ct, Dt] = ssdata(Gtraj);
Gtraj = ss(At, Bt, Ct, Dt);

Pphi = minreal(zpk(Gatt(4,1)),1e-4);    % atteso 28.57/(s(s+1.429))
Pth  = minreal(zpk(Gatt(5,2)),1e-4);    % atteso 14.29/(s(s+0.7143))
Ppsi = minreal(zpk(Gatt(6,3)),1e-4);    % atteso 10.2/(s(s+0.5102))

% Traiettoria: accelerazione comandata -> posizione, spinta -> quota
Gx = minreal(zpk(Gtraj(1,1)),1e-4);     % atteso 25/(s(s+0.0333)(s^2+10s+25))
Gy = minreal(zpk(Gtraj(2,2)),1e-4);
Gz = minreal(zpk(Gtraj(3,4)),1e-4)*m;   % atteso 1/(s(s+0.0333))

%% Performance 
ts2_traje = 5;
wn_traje = 5.83/ts2_traje;


%% Attitude design

d = 0.05; zeta = 1;
wn_att =5* wn_traje*[1;1;0.5];
I = [Ixx; Iyy; Izz];
kR = wn_att.^2;
kO = 2*zeta*wn_att - d./I;

P = {Ixx*Pphi, Iyy*Pth, Izz*Ppsi};      % deve venire 1/(s(s+d/I))
for i = 1:3
    C = tf([kO(i) kR(i)],1);
    disp(pole(feedback(P{i}*C,1)).')    % atteso -wn, -wn
end
%% Trajectory design
kp = wn_traje^2;
kd = 2*zeta*wn_traje-beta/m;

%%
fprintf("valore di kd: %.2f \n",kd)
fprintf("valore di kp: %.2f \n",kp)
fprintf("valore di kR: %.2f \n",kR)
fprintf("valore di kO: %.2f \n",kO)