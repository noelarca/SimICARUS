function U_att = actuatorModel(U_cmd, U_att, dt)
% ACTUATORMODEL  Modello degli attuatori - FITTIZIO.
%
% Per ora gli attuatori sono ideali: la posizione reale delle superfici è
% uguale a quella comandata, senza ritardo.
%
%   U_cmd  comandi comandati  [da; de; dr; throttle]
%   U_att  posizione reale al passo precedente (per ora non usata)
%   dt     passo di integrazione [s]               (per ora non usato)
%
% DA FARE: filtro passa-basso del primo ordine + velocità massima + fine corsa.

    U_att = U_cmd(:);
end
