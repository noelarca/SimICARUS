function [X, U_trim, theta_trim] = TrimExtract(commandData, nsteps)
% TRIMEXTRACT  Trim FITTIZIO: valori fissi a V = 30 m/s, h = 100 m.

    d2r = pi/180;

    V     = 30;
    h     = 100;
    alpha = 2.35*d2r;
    de    = 0.82*d2r;
    thr   = 0.20;

    theta_trim = alpha;
    X = [V*cos(alpha); 0; V*sin(alpha); 0; 0; 0; cos(alpha/2); 0; sin(alpha/2); 0; 0; 0; h];
    U_trim = [0; de; 0; thr];
end