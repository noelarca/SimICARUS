% engineModel - engine model for trhust extrapolation.
% It provides a trhust and possibly fuel consumption.
% Propeller modelling is an interpolation of the 15x8 propeller data.

% Flag = 0: no engine, 1: prop engine, 2: rocket engine

function [T, massLost] = engineModel( ...
    x, engineFlag, ...
    propData, rho, v, ...
    rckThrust, massData,dt, step, ...
    )
    dm = 0;
    if engineFlag == 0
        T = 0;
        dm = 0;
    elseif engineFlag == 1
        % Propeller engine model
        T = IDK     % This is a placeholder for the actual propeller thrust calculation, which would typically involve interpolation of propeller data based on current conditions.
        dm = 0;
    elseif engineFlag == 2
        % Rocket engine model
        T = rckThrust(step);
        massLost = massData(step);
    else
        error('Invalid engine flag. Use 0 for no engine, 1 for propeller engine, or 2 for rocket engine.');
    end
end