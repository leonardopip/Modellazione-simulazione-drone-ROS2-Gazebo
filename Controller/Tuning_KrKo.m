clear all; close all; clc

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

des_position = des_q(1:3);
des_angle = des_q(4:6);

des_linear_velocity = des_dq(1:3);
des_Omega = des_dq(4:6);

des_linear_acceleration = des_ddq(1:3);
des_OmegaRate = des_ddq(4:6);

%% Guadagni da testare

Kr_values = [0.1 1 10 100 1000];
Ko_values = [0.01 0.1 1 10 100];

% Preallocazione
results = [];

%% Simulazioni

for i = 1:length(Kr_values)

    for j = 1:length(Ko_values)

        Kr = Kr_values(i);
        Ko = Ko_values(j);

        % Guadagni sui tre assi
        kRx = Kr;
        kRy = Kr;
        kRz = Kr;

        kOx = Ko;
        kOy = Ko;
        kOz = Ko;

        fprintf('Simulazione Kr = %g, Ko = %g\n',Kr,Ko);

        try
            sys_out = sim("test1.slx");

            % Estrazione posizione
            t = sys_out.mea_q.Time;

            q = squeeze(sys_out.mea_q.Data);

            % Errore rispetto al riferimento
            error_position = q(1:3,:) - des_position(:);
            error_angle = q(4:6,:) - des_angle(:);

            % Errore quadratico integrale
            ISE_position = trapz(t,sum(error_position.^2,1));
            ISE_angle = trapz(t,sum(error_angle.^2,1));

            % Errore totale
            ISE_total = ISE_position + ISE_angle;

            % Salvataggio risultati
            results = [results;
                Kr Ko ISE_position ISE_angle ISE_total];

        catch ME
            warning('Errore simulazione Kr=%g Ko=%g: %s',...
                Kr,Ko,ME.message);
        end

    end
end

%% Risultati

Results = array2table(results,...
    'VariableNames',{'Kr','Ko','ISE_position',...
    'ISE_angle','ISE_total'});

Results = sortrows(Results,'ISE_total');

disp(Results);

%% Migliore combinazione

best = Results(1,:);

fprintf('\nMIGLIORI GUADAGNI:\n');
fprintf('Kr = %g\n',best.Kr);
fprintf('Ko = %g\n',best.Ko);
fprintf('ISE totale = %g\n',best.ISE_total);

figure

scatter3(log10(Results.Kr),...
         log10(Results.Ko),...
         log10(Results.ISE_total),...
         60,Results.ISE_total,'filled');

grid on
xlabel('log_{10}(K_R)')
ylabel('log_{10}(K_O)')
zlabel('ISE totale')
title('Confronto delle prestazioni del controllore')
colorbar