function singularity_info(D_mat, k, lambda, q_T)
    sing_tol = 1e-6; 
    det_D = det(D_mat); 
    rcond_D = rcond(D_mat);

    if det_D < sing_tol || rcond_D <1e-12 
        fprintf(['UWAGA [Iteracja %d]: Robot blisko osobliwości! ', ... 
            'det(D) = %.3e, rcond(D) = %.3e\n'], k, det_D, rcond_D); 
        fprintf(' Konfiguracja endogenna lambda: [%s]\n',...
            num2str(lambda', '%.4f ')); 
        fprintf(' Postura końcowa q(T): [%s]\n', num2str(q_T', '%.4f ')); 
    end
end