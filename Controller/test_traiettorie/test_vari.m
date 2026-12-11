clear all
close all
clc

m = 1.5; g = 9.8; beta = 0.05;
Ixx = 0.035; Iyy = 0.07; Izz = 0.098;
k = 8.55e-6; b = 1.37e-7; A= 0.22; B = 0.13;
par = [m;g;beta;Ixx;Iyy;Izz;k;b;A;B];
I = diag([Ixx,Iyy,Izz]);

tsim = 40;
dt     = 0.02;      % 50 Hz
tHover = 5;         % durata fase di salita [s]
zHoverTarget = 1;   % quota di crociera [m]

listaTraiettorie = {'linea','cerchio','elica','quadrato','otto'};

%% ========================================================================
%  TUNING VECCHIO
%  ========================================================================
kRx = 25;
kRy = 25; 
kRz = 4;
kR = diag([kRx,kRy,kRz]);

kOx = 8.57;
kOy = 9.29;
kOz = 3.49;
kO = diag([kOx,kOy,kOz]);

kp = 2.25;
kd = 2.9667;

risultati_old = struct();

for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};

    [time, q, dq, ddq] = genTraiettoria(tipo, dt, tsim, tHover, zHoverTarget);
    xTrajectory = q(:,1)'; yTrajectory = q(:,2)'; zTrajectory = q(:,3)';

    zer = zeros(size(time'));
    des_q   = [time' q(:,1)   q(:,2)   q(:,3)   zer zer zer];
    des_dq  = [time' dq(:,1)  dq(:,2)  dq(:,3)  zer zer zer];
    des_ddq = [time' ddq(:,1) ddq(:,2) ddq(:,3) zer zer zer];

    sys_out = sim("PD_simulato_2.slx");

    tm = sys_out.mea_q.Time;
    xm = squeeze(sys_out.mea_q.Data(1,1,:));
    ym = squeeze(sys_out.mea_q.Data(2,1,:));
    zm = squeeze(sys_out.mea_q.Data(3,1,:));

    ex = xm - interp1(time, xTrajectory, tm, 'linear', 'extrap');
    ey = ym - interp1(time, yTrajectory, tm, 'linear', 'extrap');
    ez = zm - interp1(time, zTrajectory, tm, 'linear', 'extrap');
    e3 = sqrt(ex.^2 + ey.^2 + ez.^2);

    risultati_old.(tipo).rms = sqrt(mean(e3.^2));
    risultati_old.(tipo).max = max(e3);
    risultati_old.(tipo).t   = tm;
    risultati_old.(tipo).e   = e3;
    risultati_old.(tipo).ref = [xTrajectory; yTrajectory; zTrajectory];
    risultati_old.(tipo).mea = [xm ym zm];
    risultati_old.(tipo).time = time;

    figure('Name',['Posizione - ' tipo ' - vecchio'])
    etichette = {'x','y','z'};
    for j = 1:3
        subplot(3,1,j)
        plot(time, risultati_old.(tipo).ref(j,:), 'r--', 'LineWidth', 2); hold on
        plot(tm, risultati_old.(tipo).mea(:,j), 'b', 'LineWidth', 1.5)
        grid on
        legend([etichette{j} ' desiderata'], [etichette{j} ' misurata'])
        ylabel([etichette{j} ' [m]'])
    end
    xlabel('Tempo [s]')
    sgtitle(['Traiettoria: ' tipo ' - tuning vecchio'])

    figure('Name',['3D - ' tipo ' - vecchio'])
    plot3(xTrajectory, yTrajectory, zTrajectory, 'k--', 'LineWidth', 2, ...
          'DisplayName', 'Desiderata'); hold on
    plot3(xm, ym, zm, 'b', 'LineWidth', 1.5, 'DisplayName', 'Misurata')
    grid on; axis equal
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]')
    legend show
    title(['Confronto traiettoria 3D - ' tipo ' - tuning vecchio'])
end

figure('Name','Errore di inseguimento - vecchio')
hold on
for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};
    plot(risultati_old.(tipo).t, risultati_old.(tipo).e, 'LineWidth', 1.3, ...
         'DisplayName', tipo);
end
grid on; legend show
xlabel('Tempo [s]'); ylabel('Errore di posizione [m]')
title('Errore di inseguimento per traiettoria - tuning vecchio')

fprintf('\nTUNING VECCHIO\n');
fprintf('%-10s %12s %12s\n', 'Traiett.', 'RMS [m]', 'Max [m]');
for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};
    fprintf('%-10s %12.4f %12.4f\n', tipo, risultati_old.(tipo).rms, risultati_old.(tipo).max);
end

%% ========================================================================
%  TUNING NUOVO
%  ========================================================================
kRx = 377.65;
kRy = 377.65; 
kRz = 94.41;
kR = diag([kRx,kRy,kRz]);

kOx = 37.41;
kOy = 38.15;
kOz = 18.92;
kO = diag([kOx,kOy,kOz]);

kp = 3.7765;
kd = 3.8533;

risultati_new = struct();

for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};

    [time, q, dq, ddq] = genTraiettoria(tipo, dt, tsim, tHover, zHoverTarget);
    xTrajectory = q(:,1)'; yTrajectory = q(:,2)'; zTrajectory = q(:,3)';

    zer = zeros(size(time'));
    des_q   = [time' q(:,1)   q(:,2)   q(:,3)   zer zer zer];
    des_dq  = [time' dq(:,1)  dq(:,2)  dq(:,3)  zer zer zer];
    des_ddq = [time' ddq(:,1) ddq(:,2) ddq(:,3) zer zer zer];

    sys_out = sim("PD_simulato_2.slx");

    tm = sys_out.mea_q.Time;
    xm = squeeze(sys_out.mea_q.Data(1,1,:));
    ym = squeeze(sys_out.mea_q.Data(2,1,:));
    zm = squeeze(sys_out.mea_q.Data(3,1,:));

    ex = xm - interp1(time, xTrajectory, tm, 'linear', 'extrap');
    ey = ym - interp1(time, yTrajectory, tm, 'linear', 'extrap');
    ez = zm - interp1(time, zTrajectory, tm, 'linear', 'extrap');
    e3 = sqrt(ex.^2 + ey.^2 + ez.^2);

    risultati_new.(tipo).rms = sqrt(mean(e3.^2));
    risultati_new.(tipo).max = max(e3);
    risultati_new.(tipo).t   = tm;
    risultati_new.(tipo).e   = e3;
    risultati_new.(tipo).ref = [xTrajectory; yTrajectory; zTrajectory];
    risultati_new.(tipo).mea = [xm ym zm];
    risultati_new.(tipo).time = time;

    figure('Name',['Posizione - ' tipo ' - nuovo'])
    etichette = {'x','y','z'};
    for j = 1:3
        subplot(3,1,j)
        plot(time, risultati_new.(tipo).ref(j,:), 'r--', 'LineWidth', 2); hold on
        plot(tm, risultati_new.(tipo).mea(:,j), 'b', 'LineWidth', 1.5)
        grid on
        legend([etichette{j} ' desiderata'], [etichette{j} ' misurata'])
        ylabel([etichette{j} ' [m]'])
    end
    xlabel('Tempo [s]')
    sgtitle(['Traiettoria: ' tipo ' - tuning nuovo'])

    figure('Name',['3D - ' tipo ' - nuovo'])
    plot3(xTrajectory, yTrajectory, zTrajectory, 'k--', 'LineWidth', 2, ...
          'DisplayName', 'Desiderata'); hold on
    plot3(xm, ym, zm, 'b', 'LineWidth', 1.5, 'DisplayName', 'Misurata')
    grid on; axis equal
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]')
    legend show
    title(['Confronto traiettoria 3D - ' tipo ' - tuning nuovo'])
end

figure('Name','Errore di inseguimento - nuovo')
hold on
for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};
    plot(risultati_new.(tipo).t, risultati_new.(tipo).e, 'LineWidth', 1.3, ...
         'DisplayName', tipo);
end
grid on; legend show
xlabel('Tempo [s]'); ylabel('Errore di posizione [m]')
title('Errore di inseguimento per traiettoria - tuning nuovo')

fprintf('\nTUNING NUOVO\n');
fprintf('%-10s %12s %12s\n', 'Traiett.', 'RMS [m]', 'Max [m]');
for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};
    fprintf('%-10s %12.4f %12.4f\n', tipo, risultati_new.(tipo).rms, risultati_new.(tipo).max);
end

%% ========================================================================
%  CONFRONTO VECCHIO vs NUOVO - errore relativo di posizione
%  errore relativo = RMS(||e||) / RMS(||riferimento||)
%  ========================================================================
nT = numel(listaTraiettorie);
relOld = zeros(1,nT);
relNew = zeros(1,nT);

for iT = 1:nT
    tipo = listaTraiettorie{iT};
    for caso = 1:2
        if caso == 1
            R = risultati_old.(tipo);
        else
            R = risultati_new.(tipo);
        end
        % riferimento portato sul tempo di simulazione
        refm = [interp1(R.time, R.ref(1,:), R.t, 'linear', 'extrap'), ...
                interp1(R.time, R.ref(2,:), R.t, 'linear', 'extrap'), ...
                interp1(R.time, R.ref(3,:), R.t, 'linear', 'extrap')];
        nRef = sqrt(mean(sum(refm.^2, 2)));
        rel  = R.rms / nRef;
        if caso == 1
            relOld(iT) = rel;
        else
            relNew(iT) = rel;
        end
    end
end

variazione = 100*(relNew - relOld)./relOld;   % negativo = il nuovo e' migliore

fprintf('\nERRORE RELATIVO DI POSIZIONE (RMS errore / RMS riferimento)\n');
fprintf('%-10s %14s %14s %16s\n', 'Traiett.', 'Vecchio [%]', 'Nuovo [%]', 'Variazione [%]');
for iT = 1:nT
    fprintf('%-10s %14.2f %14.2f %16.1f\n', listaTraiettorie{iT}, ...
        100*relOld(iT), 100*relNew(iT), variazione(iT));
end

figure('Name','Confronto errore relativo')
bar(categorical(listaTraiettorie, listaTraiettorie), 100*[relOld' relNew']);
grid on
ylabel('Errore relativo di posizione [%]')
legend('Tuning vecchio','Tuning nuovo','Location','northwest')
title('Errore relativo di posizione: vecchio vs nuovo')

%% ========================================================================
%  FUNZIONI LOCALI (una sola volta, in fondo al file)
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