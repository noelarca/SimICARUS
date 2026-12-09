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

    % Database: caricati solo se esistono (per ora le derivate sono fittizie)
    cartella = fileparts(mfilename('fullpath'));

    fileAero = fullfile(cartella, 'test', 'airData.mat');
    if isfile(fileAero)
        datiAero = load(fileAero);
        airdata  = datiAero.aerodynamicDatabase;
    else
        airdata = [];
    end

    fileMassa = fullfile(cartella, 'test', 'massData.mat');
    if isfile(fileMassa)
        datiMassa   = load(fileMassa);
        rckMassLoss = datiMassa.massDatabase;
    else
        rckMassLoss = 0;                   % nessun razzo
    end
end
