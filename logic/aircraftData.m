function [m, S, b, c, airdata, massData] = aircraftData()
    % I would like to add these parameters in a different file.
    m = 7.7; % Mass in kg (example value, can be modified based on simulation needs)
    S = 0.3; % Reference area in m^2 (example value, can be modified based on simulation needs)
    b = 1.5; % Span in m (example value, can be modified based on simulation needs)
    c = 0.2; % Chord in m (example value, can be modified based on simulation needs)

    load('/.test/airData.mat'); % Load the airData.mat file
    airdata = aerodynamicDatabase; % Assign the loaded data to the output variable
    
    load('/.test/massData.mat');
    massData = massDatabase; % Assign the loaded data to the output variable

    
end