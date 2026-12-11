clear all
close all
clc


m = 1.5; g = 9.8; beta = 0.05;
Ixx = 0.035; Iyy = 0.07; Izz = 0.098;
k = 8.55e-6; b = 1.37e-7; A= 0.22; B = 0.13;
par = [m;g;beta;Ixx;Iyy;Izz;k;b;A;B];
I = diag([Ixx,Iyy,Izz]);

%fatto a caso
% 
% kRx = 25;
% kRy = 25; 
% kRz = 4;
% 
% kR = diag([kRx,kRy,kRz]);
% 
% kOx =8.57;
% kOy=9.29;
% kOz=3.49;
% 
% kO = diag([kOx,kOy,kOz]);
% 
% kp = 2.25;
% kd = 2.9667;

% 10 volte piu veloce 3s settling
% kRx = 377.65;
% kRy = 377.65; 
% kRz = 94.41;
% 
% kR = diag([kRx,kRy,kRz]);
% 
% kOx = 37.41;
% kOy= 38.15;
% kOz= 18.92;
% 
% kO = diag([kOx,kOy,kOz]);
% 
% kp = 3.85;
% kd = 3.78;

% %8 volte piu veloce 3s settling
% kRx = 241.70;
% kRy = 241.70; 
% kRz = 60.42;
% 
% kR = diag([kRx,kRy,kRz]);
% 
% kOx = 29.66;
% kOy= 30.38;
% kOz= 15.04;
% 
% kO = diag([kOx,kOy,kOz]);
% 
% kp = 3.85;
% kd = 3.78;


% %6 volte piu veloce 3s settling
% kRx = 135.96;
% kRy = 135.96; 
% kRz = 33.99;
% 
% kR = diag([kRx,kRy,kRz]);
% 
% kOx = 21.89;
% kOy= 22.61;
% kOz= 11.15;
% kO = diag([kOx,kOy,kOz]);
% 
% kp = 3.85;
% kd = 3.78;

%8 volte piu veloce con 7s
kRx = 44.39;
kRy = 44.39; 
kRz = 11.10;

kR = diag([kRx,kRy,kRz]);

kOx = 11.90;
kOy= 12.61;
kOz= 6.15;
kO = diag([kOx,kOy,kOz]);

kp = 1.63;
kd = 0.69;





tsim = 40;
dt = 0.02; %50Hz di aggiornamento sulla traiettoria
tzero = 0:dt:10-dt;
thover = 10:dt:20-dt;
tmotion_x = 20:dt:30-dt;
tmotion_y = 30:dt:tsim-dt;

xZero = zeros(size(tzero));
yZero = zeros(size(tzero));
zZero = ones(size(tzero));


% Fase 1: step su z
xHover = zeros(size(thover));
yHover = zeros(size(thover));
%Hover = linspace(0,1,size(xHover,2));
zHover = ones(size(thover));
%zHover = zeros(size(thover));

% Fase 2: Step su x

xMotion = ones(size(tmotion_x));
yMotion = zeros(size(tmotion_x));
zMotion = ones(size(tmotion_x));
% Fase 3: Step su y
xMotion_2 = ones(size(tmotion_y));
yMotion_2 = ones(size(tmotion_y));
zMotion_2 = ones(size(tmotion_y));

% Traiettoria completa

time = 0:dt:tsim-dt;

xTrajectory = [xZero, xHover, xMotion, xMotion_2];
yTrajectory = [yZero, yHover, yMotion, yMotion_2];
zTrajectory = [zZero, zHover, zMotion, zMotion_2];

% Velocità desiderate

dxTrajectory = 0*gradient(xTrajectory,dt);
dyTrajectory = 0*gradient(yTrajectory,dt);
dzTrajectory = 0*gradient(zTrajectory,dt);

% Accelerazioni desiderate

ddxTrajectory = gradient(dxTrajectory,dt);
ddyTrajectory = gradient(dyTrajectory,dt);
ddzTrajectory = gradient(dzTrajectory,dt);

% Orientamento desiderato

phiTrajectory = zeros(size(time));
thetaTrajectory = zeros(size(time));
psiTrajectory = zeros(size(time));

% Velocità angolari desiderate

dphiTrajectory = zeros(size(time));
dthetaTrajectory = zeros(size(time));
dpsiTrajectory = zeros(size(time));

% Accelerazioni angolari desiderate

ddphiTrajectory = zeros(size(time));
ddthetaTrajectory = zeros(size(time));
ddpsiTrajectory = zeros(size(time));

% Riferimenti per Simulink

des_q = [time' xTrajectory' yTrajectory' zTrajectory' ...
         phiTrajectory' thetaTrajectory' psiTrajectory'];

des_dq = [time' dxTrajectory' dyTrajectory' dzTrajectory' ...
          dphiTrajectory' dthetaTrajectory' dpsiTrajectory'];

des_ddq = [time' ddxTrajectory' ddyTrajectory' ddzTrajectory' ...
           ddphiTrajectory' ddthetaTrajectory' ddpsiTrajectory'];


%% Simulazione
sys_out = sim("PD_simulato_2.slx");

%% FIGURA 1 - Posizione

figure

subplot(3,1,1)
plot(time,xTrajectory,'r--','LineWidth',2)
hold on
plot(sys_out.mea_q.Time,...
     squeeze(sys_out.mea_q.Data(1,1,:)),'b','LineWidth',1.5)
grid on
legend('x desiderata','x misurata')
ylabel('x [m]')

subplot(3,1,2)
plot(time,yTrajectory,'r--','LineWidth',2)
hold on
plot(sys_out.mea_q.Time,...
     squeeze(sys_out.mea_q.Data(2,1,:)),'b','LineWidth',1.5)
grid on
legend('y desiderata','y misurata')
ylabel('y [m]')

subplot(3,1,3)
plot(time,zTrajectory,'r--','LineWidth',2)
hold on
plot(sys_out.mea_q.Time,...
     squeeze(sys_out.mea_q.Data(3,1,:)),'b','LineWidth',1.5)
grid on
legend('z desiderata','z misurata')
ylabel('z [m]')
xlabel('Tempo [s]')

%% FIGURA 2 - Traiettoria 3D

figure(2)

plot3(xTrajectory,yTrajectory,zTrajectory,...
    'k--','LineWidth',2,'DisplayName','Traiettoria desiderata')

hold on

plot3(squeeze(sys_out.mea_q.Data(1,1,:)),...
      squeeze(sys_out.mea_q.Data(2,1,:)),...
      squeeze(sys_out.mea_q.Data(3,1,:)),...
      'b','LineWidth',1.5,'DisplayName','Traiettoria misurata')

grid on
axis equal

xlabel('X [m]')
ylabel('Y [m]')
zlabel('Z [m]')

legend show
title('Confronto traiettoria 3D')

