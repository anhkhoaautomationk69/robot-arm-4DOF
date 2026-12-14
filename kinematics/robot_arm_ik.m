function [q, ok, info] = robot_arm_ik(target, varargin)
% ROBOT_ARM_IK  Dong hoc nguoc GIAI TICH (closed-form) cho Robot Arm 4 DOF.
%   Dung DUNG bang DH cua robot_arm_dh.m (ban 3, goc Front), nen
%   robot_arm_dh(robot_arm_ik(p)) tra lai dung p (sai so ~1e-13 mm).
%
%   [q, ok, info] = robot_arm_ik(p)              p = [x y z] TCP (mm), q4 = 0, g = 0
%   [q, ok, info] = robot_arm_ik(p, q4, g)       q4 = goc xoay co tay (deg), g = goc tay gap
%   [q, ok, info] = robot_arm_ik(T)              T = 4x4 tu the TCP: lay vi tri va goc
%   [q, ok, info] = robot_arm_ik(T, g)           xoay q4 tu T (xem "Huong" ben duoi)
%   Tuy chon (cap ten-gia tri, dat sau cac so):
%     'Frame', 'base' (mac dinh, khung de {0}) | 'world' (he SolidWorks / Simscape World)
%     'Elbow', 'up' (mac dinh) | 'down' | 'auto' (thu 'up', neu vi pham gioi han thi 'down')
%     'CheckLimits', true (mac dinh) | false
%
%   q    = [q1 q2 q3 q4] (deg), cung quy uoc robot_arm_dh / robot_arm_traj (0 = home).
%   ok   = true neu co nghiem VA (khi CheckLimits) nam trong vung robot_arm_q_ok.
%   info : .why     ly do khong dat ('' neu dat)
%          .posErr  sai so vi tri kiem lai bang FK (mm)
%          .oriErr  goc lech giua truc ngon z5 mong muon va truc dat duoc (deg), chi khi
%                   dua vao T (robot 4 DOF khong dat duoc moi huong, xem ben duoi)
%          .reach   D/(a2+a3): ti le tam voi cua co tay (1 = duoi thang, suy bien)
%          .elbow   nhanh nghiem da dung
%
% CACH GIAI (hinh hoc, giong IK robot kieu palletizing / EEZYbot):
%   Robot luon giu tay gap NAM NGANG (hinh binh hanh), truc ngon z5 = [c1; s1; 0]. Vi vay:
%   1) Goc de q1: TCP nam tren duong thang cach truc J1 mot doan d2 = 2.5 mm (lech ngang):
%        rho = sqrt(x^2 + y^2),  r = sqrt(rho^2 - d2^2),  q1 = atan2(y, x) - atan2(d2, r)
%   2) Tam co tay (O3 = O4) trong mat phang dung cua canh tay:
%        rw = r - d5(g),  hw = z - d1
%   3) Bai toan 2 khau phang a2 = a3 = 125, TOAN BO bang atan2:
%        c = (rw^2 + hw^2 - a2^2 - a3^2) / (2*a2*a3),   s = -sqrt(1 - c^2)  (khuyu LEN)
%        gamma = atan2(s, c)                              (= e3 - e2, goc khuyu tuong doi)
%        e2 = atan2(hw, rw) - atan2(a3*s, a2 + a3*c)      (goc nang cang tay tren)
%        e3 = e2 + gamma                                  (goc tuyet doi cang tay)
%        q2 = e2 - 49.770,   q3 = e3 + 45.5121      (49.770 / -45.5121 = goc o home)
%   4) q4 = goc xoay quanh z5 (lay tu T neu co, hoac nhan truc tiep).
%   d5(g) = 140.9718 + 30*(sind(30 + g) - 0.5): TCP tien ra khi khep ngon, IK da tinh ca g.
%
% HUONG: robot 4 DOF chi dat duoc huong co dang Rz(q1)*[tay gap nam ngang]*Rx(q4).
%   Khi dua vao T, ham lay q1 tu VI TRI, q4 tu cot x cua T:
%     q4 = atan2(x5 . [-s1; c1; 0], x5 . [0; 0; -1])
%   va bao info.oriErr = goc giua T(:,3) va [c1; s1; 0]. oriErr lon = huong khong dat duoc.
%
% Vi du:
%   q = robot_arm_ik([309.299 2.5 106.644])               % -> [0 0 0 0] (home)
%   [q, ok] = robot_arm_ik([240 -110 90], 30, 40)          % xoay co tay 30 deg, khep g = 40
%   T = robot_arm_dh([20 10 -10 -30], 0); q = robot_arm_ik(T)   % -> [20 10 -10 -30]
%   q = robot_arm_ik([163.517 93.642 78.270], -30, 0, 'Frame', 'world')
%
% Xem them: robot_arm_ik_dls (IK so), robot_arm_jacobian, robot_arm_pick_place.

    % ---------------- doc tham so ----------------
    q4 = 0; g = 0; frame = 'base'; elbow = 'up'; chk = true;
    useT = isnumeric(target) && isequal(size(target), [4 4]);
    args = varargin; k = 1;
    if useT
        if numel(args) >= k && isnumeric(args{k}), g = args{k}; k = k + 1; end
    else
        if numel(args) >= k && isnumeric(args{k}), q4 = args{k}; k = k + 1; end
        if numel(args) >= k && isnumeric(args{k}), g  = args{k}; k = k + 1; end
    end
    while k + 1 <= numel(args)
        switch lower(args{k})
            case 'frame',       frame = lower(args{k + 1});
            case 'elbow',       elbow = lower(args{k + 1});
            case 'checklimits', chk   = logical(args{k + 1});
            otherwise, error('robot_arm_ik: tuy chon khong biet "%s".', args{k});
        end
        k = k + 2;
    end
    if k <= numel(args), error('robot_arm_ik: thieu gia tri cho tuy chon "%s".', args{k}); end

    Tw0 = [1 0 0 -93.7475; 0 0 1 -11.7157; 0 -1 0 174.5669; 0 0 0 1];
    if useT
        T = target;
        if strcmp(frame, 'world'), T = Tw0 \ T; end
        p = T(1:3, 4);
    else
        p = target(:);
        if numel(p) ~= 3, error('robot_arm_ik: p phai co 3 phan tu [x y z].'); end
        if strcmp(frame, 'world'), p4 = Tw0 \ [p; 1]; p = p4(1:3); end
    end

    switch elbow
        case 'auto'
            [q, ok, info] = robot_arm_ik(target, varargin{1:k0(useT, varargin)}, ...
                'Frame', frame, 'Elbow', 'up', 'CheckLimits', chk);
            if ~ok
                [q2, ok2, info2] = robot_arm_ik(target, varargin{1:k0(useT, varargin)}, ...
                    'Frame', frame, 'Elbow', 'down', 'CheckLimits', chk);
                if ok2, q = q2; ok = ok2; info = info2; end
            end
            return
        case {'up', 'down'}
        otherwise, error('robot_arm_ik: Elbow phai la ''up'', ''down'' hoac ''auto''.');
    end

    % ---------------- tham so robot (giong robot_arm_dh) ----------------
    d1 = 100.3867; d2 = 2.5; a2 = 125; a3 = 125;
    E2H = 49.7700; E3H = -45.5121;                 % goc nang cang tren / cang tay o home
    g = min(max(g, 0), 56);
    d5 = 140.9718 + 30*(sind(30 + g) - 0.5);

    q = nan(1, 4); ok = false;
    info = struct('why', '', 'posErr', NaN, 'oriErr', NaN, 'reach', NaN, 'elbow', elbow);

    % 1) goc de
    rho2 = p(1)^2 + p(2)^2;
    if rho2 <= d2^2
        info.why = 'TCP qua gan truc de J1 (rho <= d2)'; return
    end
    r  = sqrt(rho2 - d2^2);
    q1 = atan2d(p(2), p(1)) - atan2d(d2, r);
    q1 = mod(q1 + 180, 360) - 180;

    % 2-3) tam co tay + 2 khau phang
    rw = r - d5;  hw = p(3) - d1;
    D  = hypot(rw, hw);
    info.reach = D / (a2 + a3);
    if D > a2 + a3 + 1e-9
        info.why = sprintf('ngoai tam voi: co tay can %.2f mm > %.0f mm', D, a2 + a3); return
    end
    if D < 1e-9
        info.why = 'co tay trung truc vai (suy bien)'; return
    end
    % Dinh ly ham cos cho goc tuong doi gamma = e3 - e2, roi lay goc bang atan2 (on dinh so
    % hon acos, dung ca khi a2 ~= a3; Spong - Robot Modeling and Control, muc 5.3)
    cg = (rw^2 + hw^2 - a2^2 - a3^2) / (2*a2*a3);
    cg = max(-1, min(1, cg));
    sg = sqrt(1 - cg^2);
    if strcmp(elbow, 'up'), sg = -sg; end          % khuyu LEN: cang tay chui xuong (gamma < 0)
    gam = atan2d(sg, cg);                          % gamma = e3 - e2
    e2  = atan2d(hw, rw) - atan2d(a3*sg, a2 + a3*cg);
    e3  = e2 + gam;
    q2 = e2 - E2H;
    q3 = e3 - E3H;

    % 4) xoay co tay
    c1 = cosd(q1); s1 = sind(q1);
    if useT
        x5 = T(1:3, 1);
        q4 = atan2d(-s1*x5(1) + c1*x5(2), -x5(3));
        z5 = T(1:3, 3) / norm(T(1:3, 3));
        info.oriErr = acosd(max(-1, min(1, z5' * [c1; s1; 0])));
    end
    q4 = mod(q4 + 180, 360) - 180;
    q  = [q1, mod(q2 + 180, 360) - 180, mod(q3 + 180, 360) - 180, q4];

    % kiem lai bang FK (closed-form, dong nhat voi robot_arm_dh)
    Tc = robot_arm_fk_fast(q, g);
    info.posErr = norm(Tc(1:3, 4) - p);

    ok = true;
    if chk
        [ok, why] = robot_arm_q_ok([q g]);
        if ~ok, info.why = why; end
    end
end

function n = k0(useT, args)
% so tham so so (q4, g) o dau varargin
    n = 0;
    lim = 2 - useT;
    while n < numel(args) && n < lim && isnumeric(args{n + 1}), n = n + 1; end
end
