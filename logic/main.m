%% Input per la simulazione
clc
clear all
% These can be included in flightConditions.m or in a separate configuration file
flagTOLanding = input('Vuoi simulare l''atterraggio del razzo? (1 = Sì, 0 = No): ');
durata = input('Durata della simulazione [s] (-1 = quanto la missione): ');
commandDataPath = input('File di missione (.mat), Invio = nessuna missione (resta in trim): ', 's');


if isempty(commandDataPath)
    % Nessuna missione: una sola riga, tutto manuale con NaN = comandi di trim
    %              t | fa fe fr fT | psi V beta h | da  de  dr  thr | logica | gear
    commandData = [0,  0, 0, 0, 0,   0, 0, 0, 0,   NaN NaN NaN NaN,  1,       0];
    if durata == -1
        error('Senza missione la durata va data in secondi (non -1).');
    end
else
    load(commandDataPath); % il file deve contenere la matrice "commandData" a 15 colonne
end

[rho, v, turbulenceIntensity, startingAngle] = flightConditions();
[m, S, b, c, airData, massProps, rckMassLoss] = aircraftData();

dt = 0.01;                      % passo di integrazione [s] (= AP.dt in commands)

% Dati del motore
engineFlag     = 1;             % 0 = nessuno, 1 = elica, 2 = razzo
propData.T_max = 30;            % [N] spinta massima - PLACEHOLDER
rckThrust      = [];            % spinta del razzo per passo (solo se engineFlag = 2)

if durata == -1
    nsteps = round(commandData(end,1)/dt);
else
    nsteps = round(durata/dt);
end

%% Condizione iniziale
if flagTOLanding == 0
    % Trim: l'utente sceglie V, quota e angolo di rampa
    V_trim     = input('Velocità di trim [m/s]: ');
    h_trim     = input('Quota di trim [m]: ');
    gamma_trim = input('Angolo di rampa [deg]: ');
    [X, U_trim, theta_trim] = TrimExtract(V_trim, h_trim, gamma_trim, m, S, airData, propData, engineFlag);
else
    % PLACEHOLDER: velivolo fermo a terra
    X = zeros(13,1);  X(7) = 1;               % quaternione identità
    U_trim = [0; 0; 0; 0];  theta_trim = 0;
end

%% Inizializzazioni: qui il TRIM diventa il punto di partenza
X_hist = zeros(13, nsteps+1);
X_hist(:,1) = X;                % stato iniziale = stato di trim
adjustedInputs = U_trim;        % attuatori nella posizione di trim
PIDvector = [];                 % memoria dei PID per commands

%% Ciclo di integrazione
for i = 1:nsteps
    t = (i-1)*dt;

    % Turbolenza (per ora nessuna)
    if turbulenceIntensity > 0
        Xturb = turbulenceModel(X, turbulenceIntensity);
    else
        Xturb = X;
    end

    % Derivate aerodinamiche
    commandAeroData = extractCommandAeroData(adjustedInputs, airData, Xturb);

    % Motore: densità alla quota attuale (la stessa usata dal trim)
    rho_h = 1.225*((288.15 - 0.0065*X(13))/288.15)^4.2559;
    [T, massLost] = engineModel(X, engineFlag, adjustedInputs(4), propData, rho_h, norm(X(1:3)), ...
                                rckThrust, rckMassLoss, dt, i);
    massProps(1) = massProps(1) - massLost;

    % Fisica: deflessioni REALI degli attuatori e spinta
    Xphys = physEngine([adjustedInputs(1:3); T], X, dt, S, b, c, massProps, commandAeroData);

    X = Xphys;
    X_hist(:, i+1) = X;

    % Comandi per il passo successivo (autopilota o time history)
    [controlInputs, PIDvector] = commands(Xphys, t + dt, PIDvector, commandData, U_trim, theta_trim);

    % Attuatori: dal comando alla posizione reale
    adjustedInputs = actuatorModel(controlInputs(1:4), adjustedInputs, dt);
end

%% Grafico della traiettoria
figure('Name', 'Traiettoria');
plot3(X_hist(12,:), X_hist(11,:), X_hist(13,:), 'LineWidth', 1.5);
grid on; axis equal;
xlabel('Est [m]'); ylabel('Nord [m]'); zlabel('Quota [m]');
title('Traiettoria');
