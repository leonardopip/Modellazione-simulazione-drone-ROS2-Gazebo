clear all
close all
clc

%% Parametri del drone
m = 1.5; g = 9.8; beta = 0.05;
Ixx = 0.035; Iyy = 0.07; Izz = 0.098;
k = 8.55e-6; b = 1.37e-7; l = 0.25;
par = [m;g;beta;Ixx;Iyy;Izz;k;b;l];
I = diag([Ixx,Iyy,Izz]);

%% Guadagni
kRx = 100; kRy = 100; kRz = 10;
kOx = 1;   kOy = 1;   kOz = 1;

%% Parametri di simulazione
tsim   = 30;
dt     = 0.02;      % 50 Hz
tHover = 5;         % durata fase di salita [s]
zHoverTarget = 1;   % quota di crociera [m]

%% Elenco traiettorie da testare
% opzioni: 'linea', 'cerchio', 'elica', 'quadrato', 'otto'
listaTraiettorie = {'linea','cerchio','elica','quadrato','otto'};

risultati = struct();

for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};

    %% Generazione traiettoria
    [time, q, dq, ddq] = genTraiettoria(tipo, dt, tsim, tHover, zHoverTarget);

    xTrajectory = q(:,1)'; yTrajectory = q(:,2)'; zTrajectory = q(:,3)';

    %% Riferimenti per Simulink (letti dai blocchi From Workspace)
    zer = zeros(size(time'));
    des_q   = [time' q(:,1)   q(:,2)   q(:,3)   zer zer zer];
    des_dq  = [time' dq(:,1)  dq(:,2)  dq(:,3)  zer zer zer];
    des_ddq = [time' ddq(:,1) ddq(:,2) ddq(:,3) zer zer zer];

    %% Simulazione
    sys_out = sim("test1.slx");

    tm = sys_out.mea_q.Time;
    xm = squeeze(sys_out.mea_q.Data(1,1,:));
    ym = squeeze(sys_out.mea_q.Data(2,1,:));
    zm = squeeze(sys_out.mea_q.Data(3,1,:));

    %% Errore (riferimento interpolato sul tempo di simulazione)
    ex = xm - interp1(time, xTrajectory, tm, 'linear', 'extrap');
    ey = ym - interp1(time, yTrajectory, tm, 'linear', 'extrap');
    ez = zm - interp1(time, zTrajectory, tm, 'linear', 'extrap');
    e3 = sqrt(ex.^2 + ey.^2 + ez.^2);

    risultati.(tipo).rms = sqrt(mean(e3.^2));
    risultati.(tipo).max = max(e3);
    risultati.(tipo).t   = tm;
    risultati.(tipo).e   = e3;
    risultati.(tipo).ref = [xTrajectory; yTrajectory; zTrajectory];
    risultati.(tipo).mea = [xm ym zm];
    risultati.(tipo).time = time;

    %% FIGURA - Posizione (una per traiettoria)
    figure('Name',['Posizione - ' tipo])
    etichette = {'x','y','z'};
    for j = 1:3
        subplot(3,1,j)
        plot(time, risultati.(tipo).ref(j,:), 'r--', 'LineWidth', 2); hold on
        plot(tm, risultati.(tipo).mea(:,j), 'b', 'LineWidth', 1.5)
        grid on
        legend([etichette{j} ' desiderata'], [etichette{j} ' misurata'])
        ylabel([etichette{j} ' [m]'])
    end
    xlabel('Tempo [s]')
    sgtitle(['Traiettoria: ' tipo])

    %% FIGURA - 3D
    figure('Name',['3D - ' tipo])
    plot3(xTrajectory, yTrajectory, zTrajectory, 'k--', 'LineWidth', 2, ...
          'DisplayName', 'Desiderata'); hold on
    plot3(xm, ym, zm, 'b', 'LineWidth', 1.5, 'DisplayName', 'Misurata')
    grid on; axis equal
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]')
    legend show
    title(['Confronto traiettoria 3D - ' tipo])
end

%% Confronto finale degli errori
figure('Name','Errore di inseguimento')
hold on
for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};
    plot(risultati.(tipo).t, risultati.(tipo).e, 'LineWidth', 1.3, ...
         'DisplayName', tipo);
end
grid on; legend show
xlabel('Tempo [s]'); ylabel('Errore di posizione [m]')
title('Errore di inseguimento per traiettoria')

fprintf('\n%-10s %12s %12s\n', 'Traiett.', 'RMS [m]', 'Max [m]');
for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};
    fprintf('%-10s %12.4f %12.4f\n', tipo, risultati.(tipo).rms, risultati.(tipo).max);
end

%% ========================================================================
%  FUNZIONI LOCALI
%  ========================================================================
function [time, q, dq, ddq] = genTraiettoria(tipo, dt, tsim, tHover, zH)

    % Fase 1: salita verticale con profilo quintico (v e a nulle agli estremi)
    thover   = 0:dt:tHover;
    tmotion  = tHover+dt:dt:tsim;
    time     = [thover, tmotion];

    sH = quintico(thover/tHover);
    xH = zeros(size(thover));
    yH = zeros(size(thover));
    zH_ = zH*sH;

    % Fase 2: percorso parametrizzato con u in [0,1], legge oraria quintica
    tau = (tmotion - tHover)/(tsim - tHover);
    u   = quintico(tau);
    [xM, yM, zM] = percorso(tipo, u, tau);
    
    x = [xH, xM];
    y = [yH, yM];
    z = [zH_, zH + zM];   % zM e' un offset rispetto alla quota di crociera

    q   = [x' y' z'];
    dq  = [gradient(x,dt)' gradient(y,dt)' gradient(z,dt)'];
    ddq = [gradient(dq(:,1)',dt)' gradient(dq(:,2)',dt)' gradient(dq(:,3)',dt)'];
end

function [x, y, z] = percorso(tipo, u, tau)
    L = 2;      % lato / lunghezza [m]
    R = 1.5;    % raggio [m]
    switch lower(tipo)
        case 'linea'
            x = L*u;
            y = L*u;
            z = zeros(size(u));
        case 'cerchio'
            x = R*sin(2*pi*u);
            y = R*(1 - cos(2*pi*u));
            z = zeros(size(u));
        case 'elica'
            x = R*sin(4*pi*u);                 % 2 giri
            y = R*(1 - cos(4*pi*u));
            z = 1*u;                           % sale di 1 m
        case 'quadrato'
            wp   = [0 0; L 0; L L; 0 L; 0 0];
            nSeg = size(wp,1) - 1;
            seg  = min(floor(tau*nSeg) + 1, nSeg);   % lato corrente
            loc  = quintico(tau*nSeg - (seg-1));     % avanzamento sul lato
            x = wp(seg,1).' + (wp(seg+1,1) - wp(seg,1)).' .* loc;
            y = wp(seg,2).' + (wp(seg+1,2) - wp(seg,2)).' .* loc;
            z = zeros(size(u));
        case 'otto'                            % lemniscata / figura a 8
            x = R*sin(2*pi*u);
            y = (R/2)*sin(4*pi*u);
            z = zeros(size(u));
        otherwise
            error('Traiettoria "%s" non riconosciuta.', tipo);
    end
end

function s = quintico(tau)
    % polinomio di 5 grado: s(0)=0, s(1)=1, s'=s''=0 agli estremi
    tau = min(max(tau,0),1);
    s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
end