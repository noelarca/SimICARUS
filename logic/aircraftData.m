function [m, S, b, c, airdata, massProps, rckMassLoss] = aircraftData()
    % Dati del velivolo. I database vengono caricati UNA volta sola qui.

    m = 7.7;   % massa [kg]
    S = 0.3;   % superficie di riferimento [m^2]
    b = 1.5;   % apertura [m]
    c = 0.2;   % corda [m]

    % Inerzie [kg m^2] - PLACEHOLDER, da sostituire con i valori veri
    JX  = 0.40;
    JY  = 0.60;
    JZ  = 0.90;
    JXZ = 0.02;
    massProps = [m JX JY JZ JXZ];          % ordine richiesto da physEngine

    % Percorsi relativi alla cartella di questo file
    cartella = fileparts(mfilename('fullpath'));

    datiAero = load(fullfile(cartella, 'test', 'airData.mat'));
    airdata  = datiAero.aerodynamicDatabase;

    datiMassa   = load(fullfile(cartella, 'test', 'massData.mat'));
    rckMassLoss = datiMassa.massDatabase;   % massa persa dal razzo per passo
end