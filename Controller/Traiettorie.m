clear all
close all
clc


m = 1.5; g = 9.8; beta = 0.05;
Ixx = 0.035; Iyy = 0.07; Izz = 0.098;
k = 8.55e-6; b = 1.37e-7; l = 0.25;
par = [m;g;beta;Ixx;Iyy;Izz;k;b;l];
I = diag([Ixx,Iyy,Izz]);

kRx = 100;
kRy = 100;
kRz = 10;

kOx =1;
kOy=1;
kOz=1;


%% Parametri
tsim = 30;
dt = 0.02; %50Hz di aggiornamento sulla traiettoria

thover = 0:dt:5;
tmotion = 5+dt:dt:tsim;

L = 2;

%% Fase 1: Hovering e salita

xHover = zeros(size(thover));
yHover = zeros(size(thover));
zHover = linspace(0,1,length(thover));

%% Fase 2: Movimento

xMotion = L*linspace(0,1,length(tmotion));
yMotion = L*linspace(0,1,length(tmotion));
zMotion = ones(size(tmotion));

%% Traiettoria completa

time = [thover, tmotion];

xTrajectory = [xHover, xMotion];
yTrajectory = [yHover, yMotion];
zTrajectory = [zHover, zMotion];

%% Velocità desiderate

dxTrajectory = gradient(xTrajectory,dt);
dyTrajectory = gradient(yTrajectory,dt);
dzTrajectory = gradient(zTrajectory,dt);

%% Accelerazioni desiderate

ddxTrajectory = gradient(dxTrajectory,dt);
ddyTrajectory = gradient(dyTrajectory,dt);
ddzTrajectory = gradient(dzTrajectory,dt);

%% Orientamento desiderato

phiTrajectory = zeros(size(time));
thetaTrajectory = zeros(size(time));
psiTrajectory = zeros(size(time));

%% Velocità angolari desiderate

dphiTrajectory = zeros(size(time));
dthetaTrajectory = zeros(size(time));
dpsiTrajectory = zeros(size(time));

%% Accelerazioni angolari desiderate

ddphiTrajectory = zeros(size(time));
ddthetaTrajectory = zeros(size(time));
ddpsiTrajectory = zeros(size(time));

%% Riferimenti per Simulink

des_q = [time' xTrajectory' yTrajectory' zTrajectory' ...
         phiTrajectory' thetaTrajectory' psiTrajectory'];

des_dq = [time' dxTrajectory' dyTrajectory' dzTrajectory' ...
          dphiTrajectory' dthetaTrajectory' dpsiTrajectory'];

des_ddq = [time' ddxTrajectory' ddyTrajectory' ddzTrajectory' ...
           ddphiTrajectory' ddthetaTrajectory' ddpsiTrajectory'];


%% Simulazione
sys_out = sim("test1.slx");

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

