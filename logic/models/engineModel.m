% engineModel - engine model for trhust extrapolation.
% It provides a trhust and possibly fuel consumption.
% Propeller modelling is an interpolation of the 15x8 propeller data.

% Flag = 0: no engine, 1: prop engine, 2: rocket engine

function [T, massLost] = engineModel( ...
    x, engineFlag,throttle, ...
    propData, rho, v, ...
    rckThrust, massData,dt, step ...
    )
    
    if engineFlag == 0
        T = 0;
        massLost = 0;
    elseif engineFlag == 1
        % Propeller engine model
        T        = throttle * propData.T_max * (rho/1.225);     % This is a placeholder for the actual propeller thrust calculation, which would typically involve interpolation of propeller data based on current conditions.
        massLost = 0;
    elseif engineFlag == 2
        % Rocket engine model
        T = rckThrust(step);
        massLost = massData(step);
    else
        error('Invalid engine flag. Use 0 for no engine, 1 for propeller engine, or 2 for rocket engine.');
    end
end