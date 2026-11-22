% gndContactModel - ground contact model for the takeoff and landing simulation.
% It provides a simple model to simulate the ground contact forces during takeoff and landing phases of an aircraft.
% It models vertical and horizontal velocities, normal and friction forces, and the resulting accelerations.

function [ax, az, vx, vz, dvx, dvz, dz, z, dx, x] = gndContactModel(m, S, C_L, C_D, T, vx, rho, mu, vz, dt)

    normalForce = 0;                                        % Initialize normal force
    frictionForce = 0;                                      % Initialize friction force
    acceleration = 0;                                       % Initialize acceleration

    L = 0.5 * rho * (vx^2 + vz^2) * S * C_L;                % Lift force
    D_aero = 0.5 * rho * (vx^2 + vz^2) * S * C_D;           % Drag force

    if L < m * 9.81                                         % If lift is less than weight, aircraft is in contact with the ground
        normalForce = m * 9.81 - L;                         % Normal force is weight minus lift
        frictionForce = mu * normalForce;                   % Friction force is coefficient of friction times normal force
        R = D_aero + frictionForce;                         % Total drag includes aerodynamic drag and friction
        z = 0;                                              % Vertical position is at ground level
        vz = 0;                                             % Vertical velocity is zero

    else                                                    % If lift is greater than weight, aircraft is airborne
        R = D_aero;
        az = (L - m * 9.81) / m;                            % Vertical acceleration considering lift and weight
        dvz = az * dt;                                      % Change in vertical velocity
        vz = vz + dvz;                                      % Change in vertical velocity
        z = z + vz * dt;                                    % Update vertical position
        dz = vz * dt;                                       % Change in vertical position

    ax = (T - R) / m;                                       % Acceleration considering only thrust and drag
    dvx = ax * dt;                                          % Change in horizontal velocity
    vx = vx + dvx;                                          % Update horizontal velocity
    dx = vx * dt;                                           % Change in horizontal position
    x = x + dx;                                             % Update horizontal position

    end