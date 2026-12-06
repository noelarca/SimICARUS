%% Input per la simulazione
% These can be included in flightConditions.m or in a separate configuration file
flagTOLanding = input('Vuoi simulare l''atterraggio del razzo? (1 = Sì, 0 = No): ');
nsteps = input('Inserisci il numero di passi di simulazione (inserire -1 per estrapolarlo dal command data): ');
commandDataPath = input('Inserisci il comando di controllo: ');

load(commandDataPath); % Load the command data from the specified path

[rho, v, turbulenceIntensity, startingAngle] = flightConditions();
[m, S, b, c, airData, massData] = aircraftData()

if nsteps == -1
    [nsteps , ~] = size(commandData);
end

if flagTOLanding == 0
    TrimExtract(commandData, nsteps);           % PLACEHOLDER: Funzione per estrarre la condizione di trim
end

X = zeros(13)

% Intergration loop for the simulation
adjustedInputs = zeros(nsteps, 4); % Assuming there are 4 control inputs to adjust

for i = 1:nsteps
    
    
    % Perturb the wind conditions based on the turbulence intensity
    if turbulenceIntensity > 0
        Xturb = turbulenceModel(X, turbulenceIntensity); % PLACEHOLDER: Funzione per perturbare le condizioni del vento
    else
        Xturb = X;
    end

    commandAeroData = extractCommandAeroData(adjustedInputs, airData, Xturb); % PLACEHOLDER: Funzione per estrarre i dati aerodinamici dal comando di controllo

    Xphys = physEngine(v, x, dt, S, b, c, massData, commandAeroData); % PLACEHOLDER: Funzione per calcolare le condizioni fisiche del razzo


    % Extract the command for the current step
    currentCommand = commandData(i, :);

    autopilotFlag = currentCommand(1); % Assuming the first column indicates whether autopilot is on or off
    if autopilotFlag == 1
        % If autopilot is on, use the autopilot function to get the control inputs
        controlInputs = autopilot(Xphys, currentCommand); % PLACEHOLDER: Funzione per il controllo automatico
    else
        % If autopilot is off, use the manual control inputs from the command data
        controlInputs = currentCommand(2:end); % Assuming the rest of the columns are manual control inputs
    end

    adjustedInputs = sasModel(controlInputs, Xphys); % PLACEHOLDER: Funzione per regolare gli input di controllo in base alle condizioni fisiche

    

end