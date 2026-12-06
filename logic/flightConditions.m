function [rho, v, turbulenceIntensity, startingAngle] = flightConditions()

    rho = 1.225; % Air density at sea level in kg/m^3
    v = 30; % Velocity in m/s (example value, can be modified based on simulation needs)
    turbulenceIntensity = 0.1; % Turbulence intensity (example value, can be modified based on simulation needs). These values will be used for Drydon's model
    startingAngle = 5; % Starting angle in degrees (example value, can be modified based on simulation needs)

end