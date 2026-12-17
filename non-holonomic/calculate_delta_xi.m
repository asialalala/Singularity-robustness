function delta_xi= calculate_delta_xi(D_mat, gamma, I, e_k, var, J)

switch var
case 1 % 1. funckja wymierna    
    ad = abs(det(D_mat));
    beta = ad/(1+ad);
    delta_xi = -gamma * (J' / (D_mat*beta + (1-beta)*I)) * e_k;
case 2 % 2. tw. Hadamarda SŁABE BO CZASEM DZIELI PRZEZ 0
    ad = abs(det(D_mat));
    m = prod(vecnorm(D_mat,2,2));
    if ad ~= 0 && m ~= 0
       beta = ad/m;
    else
        beta = 0;
    end
    delta_xi = -gamma * (J' / (D_mat*beta + (1-beta)*I)) * e_k;

case 3 % 3. condition number
    s = svd(D_mat);
    if s(1) > 0
        beta = s(end) / s(1); 
    else 
        beta = 0; 
    end
    delta_xi = -gamma * (J' / (D_mat*beta + (1-beta)*I)) * e_k;

case 4 % 4. DLS
    kappa = 0.001;
    delta_xi = -gamma * (J' / (D_mat + kappa*I)) * e_k;

case 5 % 5. transpozycja
    delta_xi = -gamma * J'* e_k;

case 6 % 6. pseudoodwrotnoć 
    delta_xi = -gamma * (J' / (D_mat)) * e_k; % tutaj nie kończy liczyć bo osobliwoć

otherwise
    error('Nieznana opcja var = %d. Wybierz wartość od 1 do 6.', var);
end
    

end

