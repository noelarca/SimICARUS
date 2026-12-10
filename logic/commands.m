function [U_commanded, PIDvector] = commands(x, t, PIDvector, mission, U_trim, theta_trim)
% COMMANDS  Comandi comandati all'istante t (stessa logica dell'autopilota in C).
%
% INPUT
%   x          vettore di stato [u v w p q r q0 q1 q2 q3 xN yE h]'
%   t          tempo attuale [s]
%   PIDvector  memoria dei PID (alla prima chiamata passare [])
%   mission    matrice missione, 15 colonne:
%                1 | 2  3  4  5  | 6       7     8        9     | 10 11 12 13       | 14     | 15
%                t | fa fe fr fT | psi_ref V_ref beta_ref h_ref | da de dr throttle | logica | gear
%              Si usa l'ultima riga con t_riga <= t.
%              flag = 0 -> comando manuale ASSOLUTO (colonne 10-13), NaN = valore di trim
%              flag = 1 -> autopilota, insegue il riferimento (colonne 6-9)
%   U_trim     comandi di trim [da; de; dr; throttle] (calcolati dal trim)
%   theta_trim theta di trim [rad]
%
% I guadagni e i limiti dei PID sono scritti qui sotto, nella sezione
% PARAMETRI DELL'AUTOPILOTA.
%
% OUTPUT
%   U_commanded  [da; de; dr; throttle; gear]
%   PIDvector    memoria dei PID aggiornata
%
% LOGICA 1: "throttle for speed"
%   alettoni      : psi -> phi_ref   -> da
%   equilibratore : h   -> theta_ref -> de
%   timone        : beta             -> dr
%   manetta       : V                -> throttle
% I comandi dei PID sono INCREMENTI rispetto al trim (come nel C).

    %% PARAMETRI DELL'AUTOPILOTA (come le variabili globali in autopilot.c)
    %  Guadagni di partenza, provati sul modello placeholder: da ritarare.
    d2r = pi/180;

    AP.dt = 0.01;          % passo dell'autopilota [s]: DEVE essere il tempo
                           % fra due chiamate di commands nel ciclo principale

    % Quota -> theta_ref
    AP.kp_h     =  0.004;   AP.ki_h     =  0.0002;  AP.kd_h     =  0.004;   AP.tau_h     = 0.15;  AP.MAX_INT_H     = 0.10;
    % Theta -> equilibratore (segno -: de > 0 fa picchiare)
    AP.kp_theta = -1.0;     AP.ki_theta = -0.3;     AP.kd_theta = -0.2;     AP.tau_theta = 0.05;  AP.MAX_INT_THETA = 0.10;
    % Prua -> phi_ref
    AP.kp_psi   =  1.0;     AP.ki_psi   =  0;       AP.kd_psi   =  0;       AP.tau_psi   = 0.05;  AP.MAX_INT_PSI   = 0.20;
    % Phi -> alettoni
    AP.kp_phi   =  0.5;     AP.ki_phi   =  0.05;    AP.kd_phi   =  0.05;    AP.tau_phi   = 0.05;  AP.MAX_INT_PHI   = 0.10;
    % Beta -> timone
    AP.kp_beta  =  1.0;     AP.ki_beta  =  0;       AP.kd_beta  =  0;       AP.tau_beta  = 0.05;  AP.MAX_INT_BETA  = 0.10;
    % Velocità -> throttle
    AP.kp_V     =  0.05;    AP.ki_V     =  0.01;    AP.kd_V     =  0;       AP.tau_V     = 0.10;  AP.MAX_INT_V     = 0.40;

    % Limiti
    AP.max_pitch =  15*d2r;   AP.min_pitch = -10*d2r;    % theta_ref
    AP.max_roll  =  30*d2r;                              % phi_ref
    AP.lim_ail   =  20*d2r;   AP.lim_elev  =  20*d2r;   AP.lim_rud = 25*d2r;

    % Trim (dagli ingressi)
    AP.U_trim     = U_trim(:);
    AP.theta_trim = theta_trim;

    dt = AP.dt;

    %% PRIMA CHIAMATA: PIDvector tutto a zero (come in integration.c)
    if isempty(PIDvector)
        PIDvector.Int_prev_PIDh     = 0;  PIDvector.Err_prev_PIDh     = 0;  PIDvector.Deriv_prev_PIDh     = 0;
        PIDvector.Int_prev_PIDtheta = 0;  PIDvector.Err_prev_PIDtheta = 0;  PIDvector.Deriv_prev_PIDtheta = 0;
        PIDvector.Int_prev_PIDpsi   = 0;  PIDvector.Err_prev_PIDpsi   = 0;  PIDvector.Deriv_prev_PIDpsi   = 0;
        PIDvector.Int_prev_PIDphi   = 0;  PIDvector.Err_prev_PIDphi   = 0;  PIDvector.Deriv_prev_PIDphi   = 0;
        PIDvector.Int_prev_PIDbeta  = 0;  PIDvector.Err_prev_PIDbeta  = 0;  PIDvector.Deriv_prev_PIDbeta  = 0;
        PIDvector.Int_prev_PIDV     = 0;  PIDvector.Err_prev_PIDV     = 0;  PIDvector.Deriv_prev_PIDV     = 0;
    end

    %% RIGA ATTIVA DELLA MISSIONE
    k = find(mission(:,1) <= t, 1, 'last');
    if isempty(k), k = 1; end

    flag   = mission(k, 2:5);     % [fa fe fr fT]
    psi_ref  = mission(k, 6);
    V_ref    = mission(k, 7);
    beta_ref = mission(k, 8);
    h_ref    = mission(k, 9);
    cmd    = mission(k, 10:13);   % [da de dr throttle] manuali
    logica = mission(k, 14);
    gear   = mission(k, 15);

    %% GRANDEZZE DI VOLO DALLO STATO
    u = x(1);  v = x(2);  w = x(3);
    q0 = x(7); q1 = x(8); q2 = x(9); q3 = x(10);
    h = x(13);

    V     = sqrt(u^2 + v^2 + w^2);
    beta  = asin(v / V);
    phi   = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2));
    theta = asin(max(-1, min(1, 2*(q0*q2 - q3*q1))));     % limitato fra -1 e 1
    psi   = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2));

    %% COMANDI: di default quelli manuali; i canali con flag = 1 li sovrascrivono
    U_commanded = [cmd(:); gear];
    idx = isnan(U_commanded(1:4));
    U_commanded(idx) = AP.U_trim(idx);              % NaN = valore di trim

    switch logica
        case 1   % ===================== THROTTLE FOR SPEED =====================

            %% ALETTONI: psi -> phi_ref -> da
            if flag(1) == 1
                % --- Psi ---
                err_psi = atan2(sin(psi_ref - psi), cos(psi_ref - psi));
                intPsi  = PIDvector.Int_prev_PIDpsi + err_psi*dt;
                if AP.ki_psi ~= 0
                    intPsi = max(min(intPsi*AP.ki_psi, AP.MAX_INT_PSI), -AP.MAX_INT_PSI) / AP.ki_psi;
                else
                    intPsi = 0;
                end
                derivPsi_raw  = (err_psi - PIDvector.Err_prev_PIDpsi) / dt;
                derivPsi_filt = (AP.tau_psi/(AP.tau_psi+dt))*PIDvector.Deriv_prev_PIDpsi + (dt/(AP.tau_psi+dt))*derivPsi_raw;
                phi_ref = AP.kp_psi*err_psi + AP.ki_psi*intPsi + AP.kd_psi*derivPsi_filt;
                phi_ref = max(min(phi_ref, AP.max_roll), -AP.max_roll);

                % --- Phi ---
                err_phi = phi_ref - phi;
                intPhi  = PIDvector.Int_prev_PIDphi + err_phi*dt;
                if AP.ki_phi ~= 0
                    intPhi = max(min(intPhi*AP.ki_phi, AP.MAX_INT_PHI), -AP.MAX_INT_PHI) / AP.ki_phi;
                else
                    intPhi = 0;
                end
                derivPhi_raw  = (err_phi - PIDvector.Err_prev_PIDphi) / dt;
                derivPhi_filt = (AP.tau_phi/(AP.tau_phi+dt))*PIDvector.Deriv_prev_PIDphi + (dt/(AP.tau_phi+dt))*derivPhi_raw;
                outputPIDphi = AP.kp_phi*err_phi + AP.ki_phi*intPhi + AP.kd_phi*derivPhi_filt;

                U_commanded(1) = AP.U_trim(1) + outputPIDphi;

                PIDvector.Int_prev_PIDpsi = intPsi;  PIDvector.Err_prev_PIDpsi = err_psi;  PIDvector.Deriv_prev_PIDpsi = derivPsi_filt;
                PIDvector.Int_prev_PIDphi = intPhi;  PIDvector.Err_prev_PIDphi = err_phi;  PIDvector.Deriv_prev_PIDphi = derivPhi_filt;
            end

            %% EQUILIBRATORE: h -> theta_ref -> de
            if flag(2) == 1
                % --- Quota ---
                err_h = h_ref - h;
                intH  = PIDvector.Int_prev_PIDh + err_h*dt;
                if AP.ki_h ~= 0
                    intH = max(min(intH*AP.ki_h, AP.MAX_INT_H), -AP.MAX_INT_H) / AP.ki_h;
                else
                    intH = 0;
                end
                derivH_raw  = (err_h - PIDvector.Err_prev_PIDh) / dt;
                derivH_filt = (AP.tau_h/(AP.tau_h+dt))*PIDvector.Deriv_prev_PIDh + (dt/(AP.tau_h+dt))*derivH_raw;
                theta_ref = AP.theta_trim + AP.kp_h*err_h + AP.ki_h*intH + AP.kd_h*derivH_filt;
                theta_ref = max(min(theta_ref, AP.max_pitch), AP.min_pitch);

                % --- Theta ---
                err_theta = theta_ref - theta;
                intTheta  = PIDvector.Int_prev_PIDtheta + err_theta*dt;
                if AP.ki_theta ~= 0
                    intTheta = max(min(intTheta*AP.ki_theta, AP.MAX_INT_THETA), -AP.MAX_INT_THETA) / AP.ki_theta;
                else
                    intTheta = 0;
                end
                derivTheta_raw  = (err_theta - PIDvector.Err_prev_PIDtheta) / dt;
                derivTheta_filt = (AP.tau_theta/(AP.tau_theta+dt))*PIDvector.Deriv_prev_PIDtheta + (dt/(AP.tau_theta+dt))*derivTheta_raw;
                outputPIDtheta = AP.kp_theta*err_theta + AP.ki_theta*intTheta + AP.kd_theta*derivTheta_filt;

                U_commanded(2) = AP.U_trim(2) + outputPIDtheta;

                PIDvector.Int_prev_PIDh     = intH;      PIDvector.Err_prev_PIDh     = err_h;      PIDvector.Deriv_prev_PIDh     = derivH_filt;
                PIDvector.Int_prev_PIDtheta = intTheta;  PIDvector.Err_prev_PIDtheta = err_theta;  PIDvector.Deriv_prev_PIDtheta = derivTheta_filt;
            end

            %% TIMONE: beta -> dr
            if flag(3) == 1
                err_beta = beta_ref - beta;
                intBeta  = PIDvector.Int_prev_PIDbeta + err_beta*dt;
                if AP.ki_beta ~= 0
                    intBeta = max(min(intBeta*AP.ki_beta, AP.MAX_INT_BETA), -AP.MAX_INT_BETA) / AP.ki_beta;
                else
                    intBeta = 0;
                end
                derivBeta_raw  = (err_beta - PIDvector.Err_prev_PIDbeta) / dt;
                derivBeta_filt = (AP.tau_beta/(AP.tau_beta+dt))*PIDvector.Deriv_prev_PIDbeta + (dt/(AP.tau_beta+dt))*derivBeta_raw;
                outputPIDbeta = AP.kp_beta*err_beta + AP.ki_beta*intBeta + AP.kd_beta*derivBeta_filt;

                U_commanded(3) = AP.U_trim(3) + outputPIDbeta;

                PIDvector.Int_prev_PIDbeta = intBeta;  PIDvector.Err_prev_PIDbeta = err_beta;  PIDvector.Deriv_prev_PIDbeta = derivBeta_filt;
            end

            %% MANETTA: V -> throttle
            if flag(4) == 1
                err_V = V_ref - V;
                intV  = PIDvector.Int_prev_PIDV + err_V*dt;
                if AP.ki_V ~= 0
                    intV = max(min(intV*AP.ki_V, AP.MAX_INT_V), -AP.MAX_INT_V) / AP.ki_V;
                else
                    intV = 0;
                end
                derivV_raw  = (err_V - PIDvector.Err_prev_PIDV) / dt;
                derivV_filt = (AP.tau_V/(AP.tau_V+dt))*PIDvector.Deriv_prev_PIDV + (dt/(AP.tau_V+dt))*derivV_raw;
                outputPIDV = AP.kp_V*err_V + AP.ki_V*intV + AP.kd_V*derivV_filt;

                U_commanded(4) = AP.U_trim(4) + outputPIDV;

                PIDvector.Int_prev_PIDV = intV;  PIDvector.Err_prev_PIDV = err_V;  PIDvector.Deriv_prev_PIDV = derivV_filt;
            end

        otherwise
            error('commands: logica di comando %g non implementata (riga %d).', logica, k);
    end

    %% LIMITAZIONE DEI COMANDI (come nel C)
    U_commanded(1) = max(min(U_commanded(1), AP.lim_ail),  -AP.lim_ail);
    U_commanded(2) = max(min(U_commanded(2), AP.lim_elev), -AP.lim_elev);
    U_commanded(3) = max(min(U_commanded(3), AP.lim_rud),  -AP.lim_rud);
    U_commanded(4) = max(min(U_commanded(4), 1), 0);       % throttle fra 0 e 1
end
