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

kRx = 33.99;
kRy = 33.99; 
kRz = 8.50;

kR = diag([kRx,kRy,kRz]);

kOx = 10.23;
kOy= 10.95;
kOz= 5.32;
kO = diag([kOx,kOy,kOz]);

kp = 2.30;
kd = 1.36;





%%
risultati_simulink = struct();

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

    risultati_simulink.(tipo).rms = sqrt(mean(e3.^2));
    risultati_simulink.(tipo).max = max(e3);
    risultati_simulink.(tipo).t   = tm;
    risultati_simulink.(tipo).e   = e3;
    risultati_simulink.(tipo).ref = [xTrajectory; yTrajectory; zTrajectory];
    risultati_simulink.(tipo).mea = [xm ym zm];
    risultati_simulink.(tipo).time = time;

    
end


%% ===================== SIMULAZIONE ROS / GAZEBO =====================
risultati_ros = struct();

for iT = 1:numel(listaTraiettorie)
    tipo = listaTraiettorie{iT};

    [time, q, dq, ddq] = genTraiettoria(tipo, dt, tsim, tHover, zHoverTarget);
    xTrajectory = q(:,1)'; yTrajectory = q(:,2)'; zTrajectory = q(:,3)';

    zer = zeros(size(time'));
    des_q   = [time' q(:,1)   q(:,2)   q(:,3)   zer zer zer];
    des_dq  = [time' dq(:,1)  dq(:,2)  dq(:,3)  zer zer zer];
    des_ddq = [time' ddq(:,1) ddq(:,2) ddq(:,3) zer zer zer];

    sys_out = sim("PD_ros_2.slx");

    tm = sys_out.mea_q.Time;
    Pm = estraiPos(sys_out.mea_q);
    xm = Pm(:,1);
    ym = Pm(:,2);
    zm = Pm(:,3);
    ex = xm - interp1(time, xTrajectory, tm, 'linear', 'extrap');
    ey = ym - interp1(time, yTrajectory, tm, 'linear', 'extrap');
    ez = zm - interp1(time, zTrajectory, tm, 'linear', 'extrap');
    e3 = sqrt(ex.^2 + ey.^2 + ez.^2);

    risultati_ros.(tipo).rms  = sqrt(mean(e3.^2));
    risultati_ros.(tipo).max  = max(e3);
    risultati_ros.(tipo).t    = tm;
    risultati_ros.(tipo).e    = e3;
    risultati_ros.(tipo).ref  = [xTrajectory; yTrajectory; zTrajectory];
    risultati_ros.(tipo).mea  = [xm ym zm];
    risultati_ros.(tipo).time = time;
end

%% ===================== GRAFICI DI CONFRONTO =====================
colSim = [0 0.447 0.741];      % blu
colGaz = [0.85 0.325 0.098];   % arancione
etichette = {'x','y','z'};

% nome file con versione progressiva (una volta sola, prima del ciclo)
v = 1;
while isfile(sprintf('confronto_traiettorie_v%d.pdf', v))
    v = v + 1;
end
nomePDF = sprintf('confronto_traiettorie_v%d.pdf', v);

for iT = 1:numel(listaTraiettorie)
    tipo  = listaTraiettorie{iT};
    S     = risultati_simulink.(tipo);
    haGaz = isfield(risultati_ros, tipo);
    if haGaz
        G = risultati_ros.(tipo);
    end

    figure('Name',['Confronto - ' tipo])
    tl = tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
    title(tl, ['Traiettoria: ' tipo])

    nexttile(1,[3 1]); hold on
    h = gobjects(0);
    h(end+1) = plot3(S.ref(1,:), S.ref(2,:), S.ref(3,:), 'k--', 'LineWidth', 2, ...
          'DisplayName', 'Desiderata');
    h(end+1) = plot3(S.mea(:,1), S.mea(:,2), S.mea(:,3), 'Color', colSim, 'LineWidth', 1.5, ...
          'DisplayName', 'Simulata (Simulink)');
    if haGaz
        h(end+1) = plot3(G.mea(:,1), G.mea(:,2), G.mea(:,3), 'Color', colGaz, 'LineWidth', 1.5, ...
              'DisplayName', 'Simulata (Gazebo)');
    end
    grid on; axis equal; view(3)
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]')
    legend(h, 'Location','best')

    for j = 1:3
        nexttile(2*j); hold on
        hj = gobjects(0);
        hj(end+1) = plot(S.time, S.ref(j,:), 'k--', 'LineWidth', 2, 'DisplayName', 'Desiderata');
        hj(end+1) = plot(S.t, S.mea(:,j), 'Color', colSim, 'LineWidth', 1.4, ...
             'DisplayName', 'Simulata (Simulink)');
        if haGaz
            hj(end+1) = plot(G.t, G.mea(:,j), 'Color', colGaz, 'LineWidth', 1.4, ...
                 'DisplayName', 'Simulata (Gazebo)');
        end
        grid on
        ylabel([etichette{j} ' [m]'])
        if j == 1
            legend(hj, 'Location','best')
        end
    end
    xlabel('Tempo [s]')

    theme(gcf, 'light')     % sfondo bianco, testo e assi scuri
    drawnow
    exportgraphics(gcf, nomePDF, 'Append', true, 'ContentType','vector')
    theme(gcf, 'dark')      % opzionale: la figura a schermo resta scura
end
%% ===================== FUNZIONI LOCALI =====================
% (genTraiettoria, percorso, quintico: invariate, in fondo al file)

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
            s = 0.5*(1 - cos(2*pi*u));   % 0 -> 1 -> 0 (andata e ritorno)
            x = L*s;
            y = L*s;
            z = zeros(size(u));
        case 'mappatura'                       % baseline: scansione a tosaerba
            Lx = 4;  Ly = 3;  nPass = 4;       % area 4 x 3 m, 4 passate
            yy = linspace(0, Ly, nPass);       % quote y delle passate
            wp = [];
            for k = 1:nPass
                if mod(k,2) == 1
                    wp = [wp; 0 yy(k); Lx yy(k)];   %#ok<AGROW> andata
                else
                    wp = [wp; Lx yy(k); 0 yy(k)];   %#ok<AGROW> ritorno
                end
            end
            wp = [wp; 0 0];                    % rientro al punto di partenza
            nSeg = size(wp,1) - 1;

            % tempo di ogni tratto proporzionale alla sua lunghezza
            d   = vecnorm(diff(wp), 2, 2);
            cum = ([0; cumsum(d)] / sum(d)).';
            seg = ones(size(tau));
            for k = 2:nSeg
                seg(tau >= cum(k)) = k;
            end
            loc = quintico((tau - cum(seg)) ./ (cum(seg+1) - cum(seg)));
            x = wp(seg,1).' + (wp(seg+1,1) - wp(seg,1)).' .* loc;
            y = wp(seg,2).' + (wp(seg+1,2) - wp(seg,2)).' .* loc;
            z = zeros(size(u));
        case 'cerchio'
            x = R*sin(2*pi*u);
            y = R*(1 - cos(2*pi*u));
            z = zeros(size(u));
        case 'elica'
            x = R*sin(4*pi*u);
            y = R*(1 - cos(4*pi*u));
            z = 1*u;
        case 'quadrato'
            wp   = [0 0; L 0; L L; 0 L; 0 0];
            nSeg = size(wp,1) - 1;
            seg  = min(floor(tau*nSeg) + 1, nSeg);
            loc  = quintico(tau*nSeg - (seg-1));
            x = wp(seg,1).' + (wp(seg+1,1) - wp(seg,1)).' .* loc;
            y = wp(seg,2).' + (wp(seg+1,2) - wp(seg,2)).' .* loc;
            z = zeros(size(u));
        case 'otto'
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

function M = estraiPos(ts)
% Restituisce sempre una matrice N x 3 con x, y, z
d = squeeze(ts.Data);
if size(d,1) ~= numel(ts.Time)
    d = d.';
end
M = d(:,1:3);
end