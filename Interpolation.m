function interpolation(data, targetAlpha, targetBeta)
    % This function performs interpolation on the aerodynmic database.
    % It uses linear interpolation to estimate values between known data points.

    data = load(data); % Load the aerodynamic database
    alphas = data.alphas; % Extract alpha values
    betas = data.betas; % Extract beta values

    % Create a grid of known data points
    [alpha_g, beta_g] = meshgrid(alphas, betas);

    % Perform linear interpolation for the target alpha and beta
    interpolatedValue = interp2(alpha_g, beta_g, data.values, targetAlpha, targetBeta, 'linear');

end