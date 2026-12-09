function aeroData = extractCommandAeroData(adjustedInputs, airData, Xturb)
% EXTRACTCOMMANDAERODATA  FITTIZIA: restituisce sempre le stesse 54 derivate.
% Quella vera calcolerà alpha e beta da Xturb e chiamerà Interpolation su airData.
% Ordine (come in physEngine): CX.. CY.. CZ.. CL.. CM.. CN.., ognuna con
% 0 A B P Q R DA DE DR.

    %        0       A       B       P       Q       R       DA      DE      DR
    CXv = [-0.030   0.300   0       0       0       0       0       0       0    ];
    CYv = [ 0       0      -0.400  -0.050   0       0.200   0       0       0.150];
    CZv = [-0.250  -5.000   0       0      -4.000   0       0      -0.400   0    ];
    CLv = [ 0       0      -0.080  -0.450   0       0.100   0.150   0       0.010];
    CMv = [ 0.050  -0.800   0       0     -12.00    0       0      -1.200   0    ];
    CNv = [ 0       0       0.070  -0.030   0      -0.100  -0.005   0      -0.070];

    aeroData = [CXv, CYv, CZv, CLv, CMv, CNv];
end
