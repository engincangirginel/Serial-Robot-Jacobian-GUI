function [T_final, J_geom, P_e, R_e] = compute_jacobian_dh(DH_params, Joint_Types, q_values)
    % compute_jacobian_dh: Standart DH ile FK ve Jacobian hesaplar.
    %
    % GİRDİLER:
    % DH_params   : (n x 4) matris. Sütunlar: [theta, d, a, alpha]
    %               Not: Buradaki değerler SABİT değerlerdir. Değişkenler q_values'dan gelir.
    % Joint_Types : (n x 1) vektör. 0 = Revolute (Döner), 1 = Prismatic (Prizmatik)
    % q_values    : (n x 1) vektör. Mevcut eklem değişkenleri (theta veya d).
    %
    % ÇIKTILAR:
    % T_final     : (4x4) Uç işlevci dönüşüm matrisi.
    % J_geom      : (6xn) Geometrik Jacobian matrisi.
    % P_e         : (3x1) Uç işlevci pozisyonu (x,y,z).
    % R_e         : (3x3) Uç işlevci yönelimi.

    n = size(DH_params, 1); % Eklem sayısı
    
    % Bellek ayırma (Hız için)
    T_rel = cell(1, n);     % Bağıl dönüşümler (A_i)
    T_abs = cell(1, n+1);   % Mutlak dönüşümler (T_0i)
    T_abs{1} = eye(4);      % T_00 (Base frame)
    
    z = zeros(3, n+1);      % z eksenleri (z_0, z_1...)
    o = zeros(3, n+1);      % orijin noktaları (o_0, o_1...)
    
    z(:,1) = [0; 0; 1];     % z_0 (Base z-axis)
    o(:,1) = [0; 0; 0];     % o_0 (Base origin)
    
    %% 1. İLERİ KİNEMATİK DÖNGÜSÜ
    for i = 1:n
        % Tablodan sabitleri çek
        th  = DH_params(i, 1);
        d   = DH_params(i, 2);
        a   = DH_params(i, 3);
        alp = DH_params(i, 4);
        
        type = Joint_Types(i);
        q    = q_values(i);
        
        % Değişkeni yerine koy (Standart DH Kuralı)
        if type == 0 % Revolute
            th = q; % Theta değişkendir
        else         % Prismatic
            d = q;  % d değişkendir
        end
        
        % Standart DH Matrisi: Rot_z(th) * Trans_z(d) * Trans_x(a) * Rot_x(alp)
        % cos/sin hesaplarını basitleştirmek için:
        ct = cos(th); st = sin(th);
        ca = cos(alp); sa = sin(alp);
        
        T_rel{i} = [ct, -st*ca,  st*sa, a*ct;
                    st,  ct*ca, -ct*sa, a*st;
                    0,   sa,     ca,    d;
                    0,   0,      0,     1];
                    
        % Kümülatif Dönüşüm (Base'e göre)
        T_abs{i+1} = T_abs{i} * T_rel{i};
        
        % Jacobian için gerekli z ve o vektörlerini sakla
        % T_abs{i+1} aslında T_0i matrisidir.
        R_curr = T_abs{i+1}(1:3, 1:3);
        P_curr = T_abs{i+1}(1:3, 4);
        
        z(:, i+1) = R_curr(1:3, 3); % Z ekseni (3. sütun)
        o(:, i+1) = P_curr;         % Pozisyon (4. sütun)
    end
    
    % Sonuçları paketle
    T_final = T_abs{n+1};
    P_e = T_final(1:3, 4);
    R_e = T_final(1:3, 1:3);
    
    %% 2. JACOBIAN HESAPLAMA DÖNGÜSÜ
    J_geom = zeros(6, n);
    
    % Uç işlevci noktası (o_n)
    o_n = o(:, n+1);
    
    for i = 1:n
        % i. eklem için z_(i-1) ve o_(i-1) kullanılır.
        % Bizim dizimizde z(:,1) aslında z_0'dır. Yani z(:,i) kullanacağız.
        z_prev = z(:, i);
        o_prev = o(:, i);
        
        type = Joint_Types(i);
        
        if type == 0 % Revolute
            % J_v = z_(i-1) x (o_n - o_(i-1))
            J_geom(1:3, i) = cross(z_prev, (o_n - o_prev));
            % J_w = z_(i-1)
            J_geom(4:6, i) = z_prev;
        else % Prismatic
            % J_v = z_(i-1)
            J_geom(1:3, i) = z_prev;
            % J_w = 0
            J_geom(4:6, i) = [0; 0; 0];
        end
    end
end