function [X, U_trim, theta_trim] = TrimExtract(V, quota, gamma, m, S, airData, propData, engineFlag)
% TRIMEXTRACT  Condizione di trim: stessa logica di eseguiTrim del simulatore in C.
%
% INPUT   V [m/s], quota [m], gamma [deg] (angolo di rampa, > 0 in salita)
%         m [kg], S [m^2], airData (database), propData, engineFlag
% OUTPUT  X          stato di trim (13x1)
%         U_trim     comandi di trim [da; de; dr; throttle] (de in rad)
%         theta_trim theta di trim [rad]
%
% 1. Si scorre alpha da alphaMIN ad alphaMAX a passi di delta_alpha.
%    Per ogni alpha: de di trim da Cm = 0, poi si controlla l'equilibrio in Z.
%    Il primo alpha con |eq_Z| <= res è l'alpha di trim.
% 2. Con alpha e de di trim: spinta di trim dall'equilibrio in X.
% 3. Si scorre la manetta (nel C erano gli RPM) finché la spinta del motore
%    è uguale alla spinta di trim entro res_T.

    g = 9.80665;

    % --- Parametri della ricerca (come nel C) ---
    alphaMIN    = -5;          % [deg]
    alphaMAX    = 16.8;        % [deg]
    delta_alpha = 0.002;       % [deg]
    res         = 0.005;       % [N] tolleranza su eq_Z
    delta_eMAX  =  20;         % [deg] limiti equilibratore
    delta_eMIN  = -20;         % [deg]
    thrMIN      = 0;           % manetta minima
    thrMAX      = 1;           % manetta massima
    delta_thr   = 0.0001;      % passo della manetta (nel C: delta_RPM = 5)
    res_T       = 0.005;       % [N] tolleranza sulla spinta

    rho = 1.225 * ((288.15 - 0.0065*quota)/288.15)^(g/(287.05*0.0065) - 1);

    %% 1. ALPHA E DELTA_E DI TRIM
    alpha = alphaMIN;
    trovato = false;
    while alpha <= alphaMAX
        aero = derivate(V, quota, alpha, airData);
        CZSS = aero(19);  CZA = aero(20);  CZDE = aero(26);
        CMSS = aero(37);  CMA = aero(38);  CMDE = aero(44);

        deltae_TRIM = (-(CMSS + CMA*(alpha*pi/180)) / CMDE) * (180/pi);   % [deg]

        if deltae_TRIM > delta_eMAX || deltae_TRIM < delta_eMIN
            error('Trim impossibile per alpha = %.2f, limite equilibratore superato.', alpha);
        end

        CZTOT = CZSS + CZA*(alpha*pi/180) + CZDE*(deltae_TRIM*pi/180);
        eq_Z  = abs(m*g*cos((alpha + gamma)*pi/180) + 0.5*CZTOT*rho*S*V*V);

        if eq_Z <= res
            alpha_out  = alpha;
            deltae_out = deltae_TRIM;
            trovato = true;
            break;
        else
            alpha = alpha + delta_alpha;
        end
    end

    if ~trovato
        error('Impossibile trovare la condizione di trim longitudinale. Alpha fuori range.');
    end

    %% 2. SPINTA DI TRIM
    aero = derivate(V, quota, alpha_out, airData);
    CXSS = aero(1);  CXA = aero(2);  CXDE = aero(8);

    CXTOT      = CXSS + CXA*alpha_out*pi/180 + CXDE*(deltae_out*pi/180);
    theta_TRIM = alpha_out + gamma;                                       % [deg]
    T_TRIM     = m*g*sin(theta_TRIM*pi/180) - 0.5*CXTOT*rho*S*V*V;
    fprintf('T di trim: %f N\n', T_TRIM);

    %% 3. MANETTA DI TRIM
    thr = thrMIN;
    trovato = false;
    while thr <= thrMAX
        T = engineModel([], engineFlag, thr, propData, rho, V, [], 0, 0, 1);
        if abs(T_TRIM - T) <= res_T
            thr_out = thr;
            fprintf('throttle di trim: %f\n', thr_out);
            trovato = true;
            break;
        else
            thr = thr + delta_thr;
        end
    end

    if ~trovato
        error('Impossibile trovare la condizione di trim longitudinale. Throttle fuori range.');
    end

    %% STATO E COMANDI DI TRIM
    a  = alpha_out*pi/180;
    th = theta_TRIM*pi/180;
    X = [V*cos(a); 0; V*sin(a);               % u v w
         0; 0; 0;                             % p q r
         cos(th/2); 0; sin(th/2); 0;          % quaternione (phi = psi = 0)
         0; 0; quota];                        % xN yE h
    U_trim     = [0; deltae_out*pi/180; 0; thr_out];
    theta_trim = th;
end


function aero = derivate(V, quota, alpha, airData)
% Derivate all'alpha richiesto (nel C: getDerivQuota). Si costruisce uno
% stato con quell'alpha e si chiama la stessa funzione usata nel ciclo.
    a = alpha*pi/180;
    Xtmp = [V*cos(a); 0; V*sin(a); 0; 0; 0; 1; 0; 0; 0; 0; 0; quota];
    aero = extractCommandAeroData([], airData, Xtmp);
end
