clear all; close all;clc
tsim = 11.5;
m = 1.5; g = 9.8; beta = 0.05;
Ixx = 0.035; Iyy = 0.07; Izz = 0.098;
k = 8.55e-6; b = 1.37e-7; l = 0.25;
par = [m;g;beta;Ixx;Iyy;Izz;k;b;l];
I = diag([Ixx,Iyy,Izz]);



%% Posizioni desiderate
des_q = [0 0 1 0 0 0.5];
des_dq = [0 0 0 0 0 0];
des_ddq = [0 0 0 0 0 0];

%des_theta_x = des_q(4);
%des_theta_y = des_q(5);
%des_theta_z = des_q(6);

des_position = des_q(1:3);
des_angle = des_q(4:6);

des_linear_velocity = des_dq(1:3);
des_Omega = des_dq(4:6);
des_linear_acceleration = des_ddq(1:3);
des_OmegaRate = des_ddq(4:6);


%% Controller
kRx = 10;
kRy = 10;
kRz = 10;

kOx =1;
kOy=1;
kOz=1;




%%
sys_out = sim("test1.slx");
figure(1)
title("q=[1 0 1 0 0 0]")
subplot(3,1,1)
grid on, hold on
plot(sys_out.mea_q.Time, squeeze(sys_out.mea_q.Data(1,1,:)),'r' ,'DisplayName', 'x')
plot(sys_out.mea_q.Time, squeeze(sys_out.mea_q.Data(2,1,:)),'g', 'DisplayName', 'y')
plot(sys_out.mea_q.Time, squeeze(sys_out.mea_q.Data(3,1,:)),'b', 'DisplayName', 'z')
legend show
title("Posizione")
ylabel("[m]")

subplot(3,1,2)
grid on, hold on
plot(sys_out.mea_dq.Time, squeeze(sys_out.mea_dq.Data(1,1,:)),'r','DisplayName','x')
plot(sys_out.mea_dq.Time, squeeze(sys_out.mea_dq.Data(2,1,:)),'g','DisplayName','y')
plot(sys_out.mea_dq.Time, squeeze(sys_out.mea_dq.Data(3,1,:)),'b','DisplayName','z')
legend show
title("Velocità")
ylabel("[m/s]")

subplot(3,1,3)
grid on, hold on
plot(sys_out.mea_ddq.Time, squeeze(sys_out.mea_ddq.Data(1,1,:)),'r','DisplayName','x')
plot(sys_out.mea_ddq.Time, squeeze(sys_out.mea_ddq.Data(2,1,:)),'g','DisplayName','y')
plot(sys_out.mea_ddq.Time, squeeze(sys_out.mea_ddq.Data(3,1,:)),'b','DisplayName','z')
legend show
title("Accelerazione")
ylabel("[m/s^2]")
xlabel("Tempo [s]")

%angoli
figure(2)
title("q=[0 0 1 0 0 0]")
subplot(3,1,1)
grid on, hold on
plot(sys_out.mea_q.Time, squeeze(sys_out.mea_q.Data(4,1,:)),'r' ,'DisplayName', 'x')
plot(sys_out.mea_q.Time, squeeze(sys_out.mea_q.Data(5,1,:)),'g', 'DisplayName', 'y')
plot(sys_out.mea_q.Time, squeeze(sys_out.mea_q.Data(6,1,:)),'b', 'DisplayName', 'z')
legend show
title("Angoli rotazione")
ylabel("[rad]")

subplot(3,1,2)
grid on, hold on
plot(sys_out.mea_dq.Time, squeeze(sys_out.mea_dq.Data(4,1,:)),'r','DisplayName','x')
plot(sys_out.mea_dq.Time, squeeze(sys_out.mea_dq.Data(5,1,:)),'g','DisplayName','y')
plot(sys_out.mea_dq.Time, squeeze(sys_out.mea_dq.Data(6,1,:)),'b','DisplayName','z')
legend show
title("Velocità")
ylabel("[rad/s]")

subplot(3,1,3)
grid on, hold on
plot(sys_out.mea_ddq.Time, squeeze(sys_out.mea_ddq.Data(4,1,:)),'r','DisplayName','x')
plot(sys_out.mea_ddq.Time, squeeze(sys_out.mea_ddq.Data(5,1,:)),'g','DisplayName','y')
plot(sys_out.mea_ddq.Time, squeeze(sys_out.mea_ddq.Data(6,1,:)),'b','DisplayName','z')
legend show
title("Accelerazione")
ylabel("[rad/s^2]")
xlabel("Tempo [s]")
