%  SNIPPET EQUAZIONI DEL MOTO 6-DOF - assetto a quaternione
%  
%  Vettore di stato x (13 elementi):
%     x = [ u  v  w  p  q  r  q0  q1  q2  q3  xN  yE  h ]'
%           1  2  3  4  5  6  7   8   9   10  11  12  13

%  vettore comandi :
%     U = [ da  de  dr  T ]'   (alettoni, equilibratore, timone [rad],
%                               spinta [N])
%     In realtà poi non conterrà la spinta T, ma la manetta GAMMA
%     dalla quale si calcolerà la T usando un modello dell'elica
%     tipo Blade element theory.
%
%  Integrazione: Eulero semi-implicito sui residui
%  DOVREBBE ANDARE BENE.
%  EVENTUALMENTE SENNò SI PUò INTEGRARE CON RUNGE-KUTTA 4
%     x(k+1) = x(k) + dt * residui

%  La grandezza i-esima al passo attuale è pari alla grandezza al passo
%  precedente, piu' la sua velocità di variazione (dx/dt) moltiplicata per lo step
%  di tempo.
%  E' molto intuitivo: ad esempio
%      distanza nuova = distanza vecchia + velocità*intervallo di tempo
%  Tuttavia eulero non è perfetto per i simulatori. Va bene finchè si prende
%  un passo molto molto piccolo, tipo 10^-3, altrimenti rischia di creare
%  valori che esplodono. Dovrebbe andare bene per questo progetto.
%
%  
%  COME FUNZIONA TUTTO IN QUATERNIONI ?
%  In questo simulatore gli angoli di eulero non sono presenti.
%  In un simulatore con gli angoli di Eulero, gli angoli di eulero si usano
%  nelle equazioni per esprimere la forza di gravità negli
%  assi corpo e per esprimere le componenti della velocità
%  nel sistema di riferimento fisso. 
%  Usando il quaternione q = [q0 q1 q2 q3], si trovano direttamente
%  le componenti della matrice di rotazione R usando q0,q1... ecc
%  invece che sin(theta),cos(phi)... ecc
%  Poi si usano tali componenti della matrice R per trovare 
%  le componenti scomposte della forza peso e della velocità nel sistema
%  di riferimento fisso (quello della terra).
%  Ad ogni iterazione le componenti del quaternione si aggiornano,
%  con una specifica formula:
%
%      q_dot = 1/2 * Omega(p,q,r) * q
%
%              [ 0  -p  -q  -r ]
%      Omega = [ p   0   r  -q ]
%              [ q  -r   0   p ]
%              [ r   q  -p   0 ]
%
%  quindi cioè:
%
%      q0_dot = 1/2 * (      - p*q1 - q*q2 - r*q3 )
%      q1_dot = 1/2 * ( p*q0        + r*q2 - q*q3 )
%      q2_dot = 1/2 * ( q*q0 - r*q1        + p*q3 )
%      q3_dot = 1/2 * ( r*q0 + q*q1 - p*q2        )
%
%  dove p, q, r sono le velocità angolari dello stato al passo corrente.
%  Contiene solo prodotti e somme, quindi sono impossibili le singolarità.

function [X_hist] = physEngine( ...
    U, x, dt, ...
    S, b, c, massData, aeroData)

    %% DATI VELIVOLO (placeholder) 
    g   = 9.80665;          % gravità [m/s^2]

    m = massData(0);

    JX  = massData(1);      % momenti d'inerzia [kg m^2]
    JY  = massData(2);
    JZ  = massData(3);
    JXZ = massData(4);      % prodotto d'inerzia (JXY = JYZ = 0 per simmetria)

    %% DERIVATE AERODINAMICHE (placeholder)
    % Nel simulatore vero verranno lette a ogni passo con:
    %   [CX, CXA, ...] = getDerivative(database_completo, rho, alpha, beta, mach)
    % Per ora sono costanti !!!


    % Forza assiale X  (negativa = resistenza)
    CX   = aeroData(0);     CXA  =  aeroData(1);    CXB  =  aeroData(2);
    CXP  = aeroData(3);     CXQ  =  aeroData(4);    CXR  =  aeroData(5);
    CXDA = aeroData(6);     CXDE =  aeroData(7);    CXDR =  aeroData(8);
    % Forza laterale Y
    CY   = aeroData(9);     CYA  = aeroData(10);    CYB  = aeroData(11);
    CYP  = aeroData(12);    CYQ  = aeroData(13);    CYR  = aeroData(14);
    CYDA = aeroData(15);    CYDE = aeroData(16);    CYDR = aeroData(17);
    % Forza normale Z  (negativa = portanza, perché z corpo punta in basso)
    CZ   = aeroData(18);    CZA  = aeroData(19);    CZB  = aeroData(20);
    CZP  = aeroData(21);    CZQ  = aeroData(22);    CZR  = aeroData(23);
    CZDA = aeroData(24);    CZDE = aeroData(25);    CZDR = aeroData(26);
    % Momento di rollio L
    CL   = aeroData(27);    CLA  = aeroData(28);    CLB  = aeroData(29);
    CLP  = aeroData(30);    CLQ  = aeroData(31);    CLR  = aeroData(32);
    CLDA = aeroData(33);    CLDE = aeroData(34);    CLDR = aeroData(35);
    % Momento di beccheggio M
    CM   = aeroData(36);    CMA  = aeroData(37);    CMB  = aeroData(38);
    CMP  = aeroData(39);    CMQ  = aeroData(40);    CMR  = aeroData(41);
    CMDA = aeroData(42);    CMDE = aeroData(43);    CMDR = aeroData(44);
    % Momento di imbardata N
    CN   = aeroData(45);    CNA  = aeroData(46);    CNB  = aeroData(47);
    CNP  = aeroData(48);    CNQ  = aeroData(49);    CNR  = aeroData(50);
    CNDA = aeroData(51);    CNDE = aeroData(52);    CNDR = aeroData(53);

    %% CONDIZIONE INIZIALE E COMANDI 
    % Nel simulatore vero, lo stato iniziale del vettore di stato viene calcolato 
    % per la condizione di trim richiesta, se si sceglie di iniziare in volo.
    % Altrimenti, se si sceglie di decollare, sarà semplicemente il vettore di
    % stato del velivolo a terra.

    residui = zeros(13,1);           % inizializziamo il vettore dei residui
    X_hist  = zeros(13,1);   % ...e quello della storia del vettore di stato.
    X_hist(:,1) = x;

    %% CICLO DI INTEGRAZIONE (not a cycle anymore)

    % Alberto! la struttura
    % è la stessa della
    % funzione integration del simulatore di Simulazione del volo (Capello)

    % 1. SPACCHETTAMENTO DELLO STATO E DEI COMANDI
    % Per comodità, per usare le lettere, spacchettiamo il vettore di stato in delle
    % variabili con i nomi classici delle grandezze.
    
    u  = x(1);   v  = x(2);   w  = x(3);
    p  = x(4);   q  = x(5);   r  = x(6);
    q0 = x(7);   q1 = x(8);   q2 = x(9);   q3 = x(10);
    h  = x(13);

    da = U(1);   de = U(2);   dr = U(3);   T = U(4);

    
    % 2. CALCOLO DELLE VARIABILI AERODINAMICHE: V, alpha, beta, rho, Mach, q_dyn
    
    V     = sqrt(u^2 + v^2 + w^2);
    alpha = atan2(w, u);                 % [rad]
    beta  = asin(v / V);                 % [rad]

    % Modello atmosfera ISA 
    T_isa = 288.15 - 0.0065*h;                             % [K]
    rho   = 1.225 * (T_isa/288.15)^(g/(287.05*0.0065) - 1); % [kg/m^3]
    a_s   = sqrt(1.4 * 287.05 * T_isa);                    % velocità del suono [m/s]
    mach  = V / a_s;

    q_dyn = 0.5 * rho * V^2;       % pressiomne dinamica

    % Velocità angolari adimensionali
    p_adim = p * b / (2*V);
    q_adim = q * c / (2*V);
    r_adim = r * b / (2*V);

    % Qui, nel simulatore vero, si chiamerà l'interpolazione per ottenere
    % le derivate aerodinamiche ALLA CONDIZIONE DI VOLO ATTUALE. 
    % C = f(rho,alpha,beta,Mach)
    % [CX, CXA, ..., CNDR] = getDerivative(DB, rho, alpha*180/pi, beta*180/pi, mach);

    
    % 3. FORZE E MOMENTI AERODINAMICI (assi corpo) X Y Z L M N
    
    X_aer = q_dyn*S*  ( CX + CXA*alpha + CXB*beta + CXP*p_adim + CXQ*q_adim + CXR*r_adim ...
                    + CXDA*da + CXDE*de + CXDR*dr );
    Y_aer = q_dyn*S*  ( CY + CYA*alpha + CYB*beta + CYP*p_adim + CYQ*q_adim + CYR*r_adim ...
                    + CYDA*da + CYDE*de + CYDR*dr );
    Z_aer = q_dyn*S*  ( CZ + CZA*alpha + CZB*beta + CZP*p_adim + CZQ*q_adim + CZR*r_adim ...
                    + CZDA*da + CZDE*de + CZDR*dr );

    L_aer = q_dyn*S*b*( CL + CLA*alpha + CLB*beta + CLP*p_adim + CLQ*q_adim + CLR*r_adim ...
                    + CLDA*da + CLDE*de + CLDR*dr );
    M_aer = q_dyn*S*c*( CM + CMA*alpha + CMB*beta + CMP*p_adim + CMQ*q_adim + CMR*r_adim ...
                    + CMDA*da + CMDE*de + CMDR*dr );
    N_aer = q_dyn*S*b*( CN + CNA*alpha + CNB*beta + CNP*p_adim + CNQ*q_adim + CNR*r_adim ...
                    + CNDA*da + CNDE*de + CNDR*dr );

    % Propulsione: spinta lungo x corpo, passante per il baricentro
    X_prop = T;

    
    % 4. MATRICE DI ROTAZIONE R       corpo -> NED    dal quaternione

    R11 = q0^2 + q1^2 - q2^2 - q3^2;   R12 = 2*(q1*q2 - q0*q3);          R13 = 2*(q1*q3 + q0*q2);
    R21 = 2*(q1*q2 + q0*q3);           R22 = q0^2 - q1^2 + q2^2 - q3^2;  R23 = 2*(q2*q3 - q0*q1);
    R31 = 2*(q1*q3 - q0*q2);           R32 = 2*(q2*q3 + q0*q1);          R33 = q0^2 - q1^2 - q2^2 + q3^2;

    % Gravità in assi corpo: g_corpo = R' * [0; 0; g]  ->  terza riga di R
    % (equivale a: -g*sin(theta), g*sin(phi)*cos(theta),
    % g*cos(phi)*cos(theta)) ecc...
    gx = g * R31;
    gy = g * R32;
    gz = g * R33;

    
    % 5. CALCOLO DEI RESIDUI

    % --- 5a. Equazioni di forza (traslazione) ---
    residui(1) = (r*v - q*w) + gx + (X_aer + X_prop)/m;     % u_dot
    residui(2) = (p*w - r*u) + gy +  Y_aer/m;               % v_dot
    residui(3) = (q*u - p*v) + gz +  Z_aer/m;               % w_dot

    % --- 5b. Equazioni di momento (rotazione) ---
    % Rollio e imbardata sono accoppiati da JXZ:
    %   JX*p_dot - JXZ*r_dot = L_aer - (JZ-JY)*q*r + JXZ*p*q  = Ltilde
    %   JZ*r_dot - JXZ*p_dot = N_aer - (JY-JX)*p*q - JXZ*q*r  = Ntilde
    % Si risolve il sistema 2x2 in forma esatta (niente differenze finite).
    Ltilde    = L_aer - (JZ - JY)*q*r + JXZ*p*q;
    Ntilde    = N_aer - (JY - JX)*p*q - JXZ*q*r;
    Gamma = JX*JZ - JXZ^2;

    residui(4) = ( JZ *Ltilde + JXZ*Ntilde ) / Gamma;                 % p_dot
    residui(5) = ( M_aer - (JX - JZ)*p*r - JXZ*(p^2 - r^2) ) / JY;    % q_dot
    residui(6) = ( JXZ*Ltilde + JX *Ntilde ) / Gamma;                 % r_dot

    % % --- 5c. Cinematica del quaternione: q_dot = 1/2 * Omega(p,q,r) * q ---
    % residui(7)  = 0.5 * (        - p*q1 - q*q2 - r*q3 );    % q0_dot
    % residui(8)  = 0.5 * ( p*q0          + r*q2 - q*q3 );    % q1_dot
    % residui(9)  = 0.5 * ( q*q0 - r*q1          + p*q3 );    % q2_dot
    % residui(10) = 0.5 * ( r*q0 + q*q1 - p*q2          );    % q3_dot
    % 
    % % --- 5d. Navigazione: [xN_dot; yE_dot; zD_dot] = R * [u; v; w] ---
    % residui(11) =   R11*u + R12*v + R13*w;                  % xN_dot
    % residui(12) =   R21*u + R22*v + R23*w;                  % yE_dot
    % residui(13) = -(R31*u + R32*v + R33*w);                 % h_dot = -zD_dot
    % 
    % 
    % % 6. AGGIORNAMENTO DELLO VETTORE DI STATO (Eulero semi-implicito)
    % 
    % % 6a. Velocità (lineari e angolari): residui dinamici del passo corrente
    % x(1:6) = x(1:6) + dt * residui(1:6);
    % 
    % % 6b. Assetto e posizione: cinematica ricalcolata con le velocità NUOVE
    % %     (R e q0..q3 restano quelli del passo corrente)
    % u = x(1);   v = x(2);   w = x(3);
    % p = x(4);   q = x(5);   r = x(6);
    % 
    % residui(7)  = 0.5 * (        - p*q1 - q*q2 - r*q3 );    % q0_dot
    % residui(8)  = 0.5 * ( p*q0          + r*q2 - q*q3 );    % q1_dot
    % residui(9)  = 0.5 * ( q*q0 - r*q1          + p*q3 );    % q2_dot
    % residui(10) = 0.5 * ( r*q0 + q*q1 - p*q2          );    % q3_dot
    % residui(11) =   R11*u + R12*v + R13*w;                  % xN_dot
    % residui(12) =   R21*u + R22*v + R23*w;                  % yE_dot
    % residui(13) = -(R31*u + R32*v + R33*w);                 % h_dot
    % 
    % x(7:13) = x(7:13) + dt * residui(7:13);

    % --- 5c-5d. Cinematica quaternione + navigazione ---
    kinDot = computeKinematics(u, v, w, p, q, r, q0, q1, q2, q3, R);
    residui(7:13) = kinDot;

    % 6. AGGIORNAMENTO DELLO VETTORE DI STATO (Eulero semi-implicito)

    % 6a. Velocità (lineari e angolari): residui dinamici del passo corrente
    x(1:6) = x(1:6) + dt * residui(1:6);

    % 6b. Assetto e posizione: cinematica ricalcolata con le velocità NUOVE
    u = x(1);   v = x(2);   w = x(3);
    p = x(4);   q = x(5);   r = x(6);

    kinDot = computeKinematics(u, v, w, p, q, r, q0, q1, q2, q3, R);
    x(7:13) = x(7:13) + dt * kinDot;

    % Rinormalizzazione del quaternione (|q| = 1)
    % questa operazione è necessaria quando si usa il quaternione.
    % Un quaternione rappresenta una rotazione nello spazio tridimensionale
    % se e solo se è quaternione con norma uguale ad 1.
    % Integrando con Eulero ad ogni passo la norma del quaternione diverge leggermente
    % da 1. Noi ci assicuriamo che rimanga sempre uguale ad 1.

    nq      = sqrt(x(7)^2 + x(8)^2 + x(9)^2 + x(10)^2);
    x(7:10) = x(7:10) / nq;
    % i valori dei singoli elementi q0 q1 q2 q3 cambiano, ma mantengono la
    % loro proporzionalità.

    X_hist(:,1) = x;
end

% AI slop warining, ho solo visto la possibilità di un'ottimizzazione della
% leggibilità.

function kinDot = computeKinematics(u, v, w, p, q, r, q0, q1, q2, q3, R)
    kinDot = zeros(7, 1);
    
    % Quaternione
    kinDot(1) = 0.5 * (-p*q1 - q*q2 - r*q3);
    kinDot(2) = 0.5 * ( p*q0 + r*q2 - q*q3);
    kinDot(3) = 0.5 * ( q*q0 - r*q1 + p*q3);
    kinDot(4) = 0.5 * ( r*q0 + q*q1 - p*q2);
    
    % Navigazione
    kinDot(5) =  R(1,1)*u + R(1,2)*v + R(1,3)*w;
    kinDot(6) =  R(2,1)*u + R(2,2)*v + R(2,3)*w;
    kinDot(7) = -(R(3,1)*u + R(3,2)*v + R(3,3)*w);
end