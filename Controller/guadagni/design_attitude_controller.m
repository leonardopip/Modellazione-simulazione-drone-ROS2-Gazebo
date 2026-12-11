clear all 
close all
clc

S = load("linearizzazioni/sys_linea_attitude_controller.mat");
sys = S.linsys1;
[A,B,C,D] = ssdata(sys)

eig(A)