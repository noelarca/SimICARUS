%% Input per la simulazione
% These can be included in flightConditions.m or in a separate configuration file
flagTOLanding = input('Vuoi simulare l''atterraggio del razzo? (1 = Sì, 0 = No): ');
nsteps = input('Inserisci il numero di passi di simulazione (inserire -1 per estrapolarlo dal command data): ');
commandDataPath = input('Inserisci il file di missione (.mat): ', 's');   % MODIFICATO: 's' = il percorso è testo

load(commandDataPath); % Load the command data from the specified path
                       % il file deve contenere la matrice "commandData" a 15 colonne
                       % (stessa struttura della missione letta da commands.m)

[rho, v, turbulenceIntensity, startingAngle] = flightConditions();
[m, S, b, c, airData, massProps, rckMassLoss] = aircraftData();      % MODIFICATO: nuove uscite e ";"

dt = 0.01;                      % AGGIUNTO: passo di integrazione [s] (= AP.dt in commands)

% AGGIUNTO: dati del motore
engineFlag     = 1;             % 0 = nessuno, 1 = elica, 2 = razzo
propData.T_max = 30;            % [N] spinta massima - PLACEHOLDER
rckThrust      = [];            % spinta del razzo per passo (solo se engineFlag = 2)

if nsteps == -1
    nsteps = round(commandData(end,1)/dt);   
end

if flagTOLanding == 0
    % MODIFICATO: TrimExtract ora deve RESTITUIRE stato e comandi di trim
    [X, U_trim, theta_trim] = TrimExtract(commandData, nsteps);           % PLACEHOLDER: Funzione per estrarre la condizione di trim
else
    % AGGIUNTO: PLACEHOLDER velivolo fermo a terra
    X = zeros(13,1);  X(7) = 1;               % quaternione identità
    U_trim = [0; 0; 0; 0];  theta_trim = 0;
end

% MODIFICATO: X era zeros(13) (matrice 13x13); ora lo stato è quello iniziale (13x1)
X_hist = zeros(13, nsteps+1);   % AGGIUNTO: storico dello stato
X_hist(:,1) = X;

% Intergration loop for the simulation
adjustedInputs = U_trim;        % MODIFICATO: posizione REALE degli attuatori [da; de; dr; throttle],
                                % parte dal trim (prima era zeros(nsteps, 4))
PIDvector = [];                 % AGGIUNTO: memoria dei PID per commands

for i = 1:nsteps
    t = (i-1)*dt;               % AGGIUNTO: tempo attuale

    % Perturb the wind conditions based on the turbulence intensity
    if turbulenceIntensity > 0
        Xturb = turbulenceModel(X, turbulenceIntensity); % PLACEHOLDER: Funzione per perturbare le condizioni del vento
    else
        Xturb = X;
    end

    commandAeroData = extractCommandAeroData(adjustedInputs, airData, Xturb); % PLACEHOLDER: Funzione per estrarre i dati aerodinamici dal comando di controllo

    
    [T, massLost] = engineModel(X, engineFlag, adjustedInputs(4), propData, rho, norm(X(1:3)), ...
                                rckThrust, rckMassLoss, dt, i);
    massProps(1) = massProps(1) - massLost;

    % MODIFICATO: physEngine riceve le deflessioni REALI degli attuatori e la spinta
    Xphys = physEngine([adjustedInputs(1:3); T], X, dt, S, b, c, massProps, commandAeroData);

    X = Xphys;                  
    X_hist(:, i+1) = X;         % storico


    % Extract the command for the current step
    [controlInputs, PIDvector] = commands(Xphys, t + dt, PIDvector, commandData, U_trim, theta_trim);

    % 
    % dal comando alla posizione reale (filtro passa-basso, rate limit, fine corsa)
    adjustedInputs = actuatorModel(controlInputs(1:4), adjustedInputs, dt);


end
    
    %% Grafico della traiettoria
figure('Name', 'Traiettoria');
plot3(X_hist(12,:), X_hist(11,:), X_hist(13,:), 'LineWidth', 1.5);
grid on; axis equal;
xlabel('Est [m]'); ylabel('Nord [m]'); zlabel('Quota [m]');
title('Traiettoria');