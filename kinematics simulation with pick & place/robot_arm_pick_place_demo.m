function out = robot_arm_pick_place_demo(tasks, opt)
% ROBOT_ARM_PICK_PLACE_DEMO  MO PHONG DONG HOC CHINH: pick and place NHIEU VAT, NHIEU VI TRI,
%   NHIEU TU THE. Robot trong Mechanics Explorer (Simscape), robot que va do thi MATLAB chuyen
%   dong DONG BO theo thoi gian thuc.
%   Thuat toan: 5 file robot_arm_dh, robot_arm_fk_fast, robot_arm_ik, robot_arm_jacobian,
%   robot_arm_q_ok. Simscape can them Robot_Arm_sim.slx va robot_arm_traj_samples.m.
%
%   robot_arm_pick_place_demo                 chay 4 vat mau (Mechanics Explorer + MATLAB)
%   out = robot_arm_pick_place_demo(tasks)    tu dinh nghia danh sach vat
%   out = robot_arm_pick_place_demo(tasks, opt)
%
%   tasks(k) : struct voi cac truong
%       .pick     [x y z] vi tri tam vat can gap, khung de {0} (mm)
%       .place    [x y z] vi tri dat vat (mm)
%       .psiPick  goc xoay co tay q4 khi gap (deg)      (tu the tay gap)
%       .psiPlace goc xoay co tay q4 khi dat (deg)
%       .gClose   goc tay gap khi kep vat (deg, 0..56)
%   opt (tuy chon): .hApp (50 mm) do cao tiep can, .dt (0.02 s = 50 Hz nhu servo),
%       .Tjoint (1.5 s) .Tline (1.0 s) .Tgrip (0.6 s) .Ttransfer (2.0 s),
%       .animate (true), .speed (1 = toc do that), .plot (true)
%       .sim (true) = chay trong Simscape Robot_Arm_sim: robot trong Mechanics Explorer,
%                     robot que va do thi MATLAB chuyen dong DONG BO theo thoi gian thuc
%                     (can robot_arm_traj_samples.m va Robot_Arm_sim.slx trong thu muc hien tai;
%                     neu khong co thi tu dong chi chay mo phong MATLAB). sim = false: chi MATLAB.
%
%   DAY LA FILE MO PHONG DONG HOC CHINH: quintic khong gian khop cho doan di chuyen tu do,
%   quintic theo DUONG THANG cua TCP (IK atan2 tung mau) cho doan ha / nhac / khep / mo ngon.
%
%   CHAY (trong thu muc robotics):
%     robot_arm_pick_place_demo                          % Mechanics Explorer + robot que + do thi
%     out = robot_arm_pick_place_demo(tasks)             % danh sach vat rieng
%     robot_arm_pick_place_demo([], struct('sim', false))   % chi MATLAB
%
%   Vi du:
%     tasks = struct('pick', {[240 -110 85], [280 -40 110]}, ...
%                    'place', {[220 120 90], [200 150 80]}, ...
%                    'psiPick', {0, 30}, 'psiPlace', {0, -45}, 'gClose', {40, 35});
%     out = robot_arm_pick_place_demo(tasks);
%
% MOI VAT GOM 7 DOAN (doan bat dau/ket thuc van toc = 0, profile bac 5):
%   1 tu the hien tai -> tren diem gap   (noi suy khop)
%   2 ha thang xuong diem gap            (duong thang, IK atan2 tung mau)
%   3 khep ngon                          (TCP dung yen: IK bu d5(g))
%   4 nhac thang len                     (duong thang)
%   5 chuyen sang tren diem dat          (noi suy khop)
%   6 ha thang xuong diem dat            (duong thang)
%   7 mo ngon roi nhac len               (TCP dung yen, roi duong thang)
%   Ket thuc: ve home. Van toc khop tren doan thang tinh bang Jacobian:
%   dq = Jt \ [v - z5*d5'(g)*dg; dpsi].
%
% out: .t .Q (Nx5 [q1 q2 q3 q4 g] deg) .Qd (deg/s) .P (Nx3 TCP) .phase (mo ta tung mau)
%      .check (ket qua kiem tra)

    if nargin < 1 || isempty(tasks), tasks = localDefaultTasks(); end
    if nargin < 2, opt = struct(); end
    if ~isfield(opt, 'sim'), opt.sim = true; end              % MAC DINH: chay ca Mechanics Explorer
    if opt.sim && ~(exist('robot_arm_traj_samples', 'file') && exist('Robot_Arm_sim', 'file'))
        warning(['Khong thay Robot_Arm_sim.slx / robot_arm_traj_samples.m trong thu muc hien tai: ' ...
                 'chi chay mo phong MATLAB. Muon xem Mechanics Explorer hay cd vao thu muc robotics.']);
        opt.sim = false;
    end
    if opt.sim && ~isfield(opt, 'dt'), opt.dt = 0.005; end     % Simscape: lay mau day cho muot
    def = struct('sim', true, 'mdl', 'Robot_Arm_sim', 'hApp', 50, 'gOpen', 0, 'dt', 0.02, 'Tjoint', 1.5, 'Tline', 1.0, ...
                 'Tgrip', 0.6, 'Ttransfer', 2.0, 'animate', true, 'speed', 1, 'plot', true);
    fn = fieldnames(def);
    for i = 1:numel(fn), if ~isfield(opt, fn{i}), opt.(fn{i}) = def.(fn{i}); end, end
    up = [0 0 opt.hApp];
    K  = numel(tasks);

    % ---------- 1) kiem tra truoc moi diem then chot ----------
    fprintf('\n=== PICK AND PLACE: %d vat ===\n', K);
    for k = 1:K
        tk = tasks(k);
        localIK(tk.pick + up,  tk.psiPick,  opt.gOpen,  sprintf('vat %d: tren diem gap', k));
        localIK(tk.pick,       tk.psiPick,  tk.gClose,  sprintf('vat %d: diem gap', k));
        localIK(tk.place + up, tk.psiPlace, tk.gClose,  sprintf('vat %d: tren diem dat', k));
        localIK(tk.place,      tk.psiPlace, opt.gOpen,  sprintf('vat %d: diem dat', k));
        fprintf('  Vat %d: gap [%s] (q4 = %g)  ->  dat [%s] (q4 = %g), kep g = %g\n', k, ...
                num2str(tk.pick, '%.0f '), tk.psiPick, num2str(tk.place, '%.0f '), tk.psiPlace, tk.gClose);
    end

    % ---------- 2) tao quy dao ----------
    S = struct('t', 0, 'Q', zeros(1, 5), 'Qd', zeros(1, 5), 'phase', {{'home'}}, 'lineErr', 0, 'ikErr', 0);
    iGrab = zeros(1, K); iRel = zeros(1, K);
    for k = 1:K
        tk = tasks(k);
        qa = [localIK(tk.pick + up, tk.psiPick, opt.gOpen, '') opt.gOpen];
        S = localJoint(S, qa, opt.Tjoint, sprintf('vat %d: toi tren diem gap', k), opt.dt);
        S = localLine(S, tk.pick + up, tk.pick, tk.psiPick, tk.psiPick, opt.gOpen, opt.gOpen, ...
                      opt.Tline, sprintf('vat %d: ha xuong gap', k), opt.dt);
        S = localLine(S, tk.pick, tk.pick, tk.psiPick, tk.psiPick, opt.gOpen, tk.gClose, ...
                      opt.Tgrip, sprintf('vat %d: khep ngon', k), opt.dt);
        iGrab(k) = numel(S.t);
        S = localLine(S, tk.pick, tk.pick + up, tk.psiPick, tk.psiPick, tk.gClose, tk.gClose, ...
                      opt.Tline, sprintf('vat %d: nhac len', k), opt.dt);
        qb = [localIK(tk.place + up, tk.psiPlace, tk.gClose, '') tk.gClose];
        S = localJoint(S, qb, opt.Ttransfer, sprintf('vat %d: chuyen sang diem dat', k), opt.dt);
        S = localLine(S, tk.place + up, tk.place, tk.psiPlace, tk.psiPlace, tk.gClose, tk.gClose, ...
                      opt.Tline, sprintf('vat %d: ha xuong dat', k), opt.dt);
        iRel(k) = numel(S.t);
        S = localLine(S, tk.place, tk.place, tk.psiPlace, tk.psiPlace, tk.gClose, opt.gOpen, ...
                      opt.Tgrip, sprintf('vat %d: mo ngon', k), opt.dt);
        S = localLine(S, tk.place, tk.place + up, tk.psiPlace, tk.psiPlace, opt.gOpen, opt.gOpen, ...
                      opt.Tline, sprintf('vat %d: nhac len', k), opt.dt);
    end
    S = localJoint(S, [0 0 0 0 0], opt.Tjoint, 've home', opt.dt);

    % ---------- 3) kiem tra ----------
    N = numel(S.t); P = zeros(N, 3); bad = 0;
    for i = 1:N
        T = robot_arm_fk_fast(S.Q(i, 1:4), S.Q(i, 5)); P(i, :) = T(1:3, 4)';
        if ~robot_arm_q_ok(S.Q(i, :)), bad = bad + 1; end
    end
    Qd_num = zeros(N, 5);
    for c = 1:5, Qd_num(:, c) = gradient(S.Q(:, c), S.t); end
    in = 3:N-2;
    chk.samplesOutOfLimits = bad;
    chk.ikPosErr_mm   = S.ikErr;
    chk.lineDev_mm    = S.lineErr;
    chk.velJ_vs_num   = max(max(abs(S.Qd(in, :) - Qd_num(in, :))));
    chk.maxSpeed_degs = max(abs(S.Qd));
    fprintf('\nTong thoi gian %.1f s, %d mau (%.0f Hz)\n', S.t(end), N, 1/opt.dt);
    fprintf('Kiem tra: mau vuot gioi han = %d | sai so IK = %.1e mm | lech duong thang = %.1e mm\n', ...
            bad, S.ikErr, S.lineErr);
    fprintf('          van toc Jacobian so voi dao ham so: %.2f deg/s\n', chk.velJ_vs_num);
    fprintf('          toc do khop lon nhat [q1 q2 q3 q4 g] = [%s] deg/s\n', num2str(chk.maxSpeed_degs, '%.1f '));

    out = struct('t', S.t, 'Q', S.Q, 'Qd', S.Qd, 'P', P, 'phase', {S.phase}, ...
                 'tasks', tasks, 'iGrab', iGrab, 'iRelease', iRel, 'check', chk, 'simOut', []);

    % ---------- 4) mo phong + ve ----------
    if opt.sim
        % Simscape (Mechanics Explorer) + robot que + do thi chay DONG BO theo thoi gian thuc
        if ~exist('robot_arm_traj_samples', 'file')
            error('Thieu robot_arm_traj_samples.m: chay ham nay trong thu muc robotics.');
        end
        mdl = opt.mdl;
        if ~bdIsLoaded(mdl)
            if exist([mdl '.slx'], 'file'), load_system(mdl);
            else, error('Khong thay %s.slx (chay robot_arm_simscape_setup truoc).', mdl);
            end
        end
        Qdd = zeros(size(S.Qd));
        for c = 1:5, Qdd(:, c) = gradient(S.Qd(:, c), S.t); end
        robot_arm_traj_samples(S.t, S.Q, S.Qd, Qdd, mdl);  % quy dao bat dau o home
        try, set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on'); catch, end   % luon mo Mechanics Explorer
        open_system(mdl);
        H = localSetupFig(out);
        if opt.animate
            localPlaySim(H, out, mdl, opt.speed);
        else
            out.simOut = sim(mdl);
            localDraw(H, out, numel(out.t));
        end
    elseif opt.animate || opt.plot
        H = localSetupFig(out);
        if opt.animate, localPlayClock(H, out, opt.speed);
        else, localDraw(H, out, numel(out.t)); end
    end
end

% ======================================================================
function tasks = localDefaultTasks()
% 4 vat mau: vi tri va goc xoay co tay khac nhau (khung de {0}, z0 = 0 la mat ban)
    tasks = struct( ...
        'pick',     {[240 -110  85], [280  -40 110], [210 -150  90], [300   30 100]}, ...
        'place',    {[220  120  90], [200  150  80], [270   80 130], [200 -130  75]}, ...
        'psiPick',  {  0,              30,            -30,             90}, ...
        'psiPlace', {  0,             -45,             60,              0}, ...
        'gClose',   { 40,              35,             45,             30});
end

function q = localIK(p, psi, g, ten)
    [q, ok, info] = robot_arm_ik(p, psi, g);
    if ~ok
        error('Khong dat duoc %s [%s] mm, q4 = %g, g = %g: %s', ten, num2str(p, '%.1f '), psi, g, info.why);
    end
end

function [s, ds] = localQuintic(n, T)
    tau = (1:n)' / n;
    s  = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
    ds = (30*tau.^2 - 60*tau.^3 + 30*tau.^4) / T;
end

function S = localAppend(S, Qk, Qdk, T, name)
    n = size(Qk, 1);
    S.t  = [S.t; S.t(end) + (1:n)'/n*T];
    S.Q  = [S.Q; Qk];
    S.Qd = [S.Qd; Qdk];
    S.phase = [S.phase; repmat({name}, n, 1)];
end

function S = localJoint(S, qB, T, name, dt)
% noi suy khop bac 5 tu tu the hien tai den qB = [q1..q4 g]
    qA = S.Q(end, :); n = max(2, round(T / dt));
    [s, ds] = localQuintic(n, T);
    Qk = repmat(qA, n, 1) + s * (qB - qA);
    for i = 1:n
        [ok, why] = robot_arm_q_ok(Qk(i, :));
        if ~ok, error('Doan "%s": tu the trung gian khong hop le (%s).', name, why); end
    end
    S = localAppend(S, Qk, ds * (qB - qA), T, name);
end

function S = localLine(S, pA, pB, psiA, psiB, gA, gB, T, name, dt)
% duong thang Descartes pA -> pB (co the pA = pB khi chi khep/mo ngon)
    n = max(2, round(T / dt));
    [s, ds] = localQuintic(n, T);
    pA = pA(:); pB = pB(:); dp = pB - pA;
    Qk = zeros(n, 5); Qdk = zeros(n, 5);
    for i = 1:n
        p = pA + s(i)*dp; psi = psiA + s(i)*(psiB - psiA); g = gA + s(i)*(gB - gA);
        [q, ok, info] = robot_arm_ik(p, psi, g);
        if ~ok, error('Doan "%s": %s', name, info.why); end
        S.ikErr = max(S.ikErr, info.posErr);
        % van toc khop tu Jacobian: [v; dpsi] = Jt*dq + [z5*d5'(g)*dg; 0]
        [~, Jt] = robot_arm_jacobian(q, g);
        gdot = ds(i)*(gB - gA);
        d5p  = 30*cosd(30 + g)*pi/180;                       % mm / deg
        rhs  = [ds(i)*dp - [cosd(q(1)); sind(q(1)); 0]*d5p*gdot; deg2rad(ds(i)*(psiB - psiA))];
        Qk(i, :)  = [q g];
        Qdk(i, :) = [rad2deg((Jt \ rhs)') gdot];
        if norm(dp) > 1e-9
            Tc = robot_arm_fk_fast(q, g); pc = Tc(1:3, 4) - pA; u = dp / norm(dp);
            S.lineErr = max(S.lineErr, norm(pc - (pc'*u)*u));
        end
    end
    S = localAppend(S, Qk, Qdk, T, name);
end

function H = localSetupFig(out)
% Mot cua so: trai = robot 3D, phai = goc khop, toc do khop, vi tri TCP.
% TOI UU: tinh san moi khung hinh truoc khi chay; trong luc chay chi con lenh set().
    H.isOct = exist('OCTAVE_VERSION', 'builtin') > 0;
    H.useAL = ~H.isOct && exist('animatedline', 'file') > 0;     % them diem O(1) moi khung
    N = numel(out.t); K = numel(out.tasks); tEnd = out.t(end);
    dt = out.t(2) - out.t(1);
    H.dec = max(1, round(0.02 / dt));          % do thi lay mau 50 Hz (du min cho mat nguoi)

    % ----- tinh san: khop robot, 2 ngon, vat cho tung mau -----
    H.O = zeros(3, 6, N); H.A = zeros(3, 2, N); H.B = zeros(3, 2, N); H.C = zeros(3, K, N);
    for i = 1:N
        q = out.Q(i, 1:4); g = out.Q(i, 5);
        [T, Ti] = robot_arm_dh(q, g);
        for j = 1:5, H.O(:, j + 1, i) = Ti{j}(1:3, 4); end
        w  = max(48.6 - 60*(cosd(30) - cosd(30 + g)), 2);        % do mo ngon (uoc tinh)
        y5 = T(1:3, 2); z5 = T(1:3, 3); p = T(1:3, 4);
        H.A(:, :, i) = [p + w/2*y5 - 15*z5, p + w/2*y5 + 15*z5];
        H.B(:, :, i) = [p - w/2*y5 - 15*z5, p - w/2*y5 + 15*z5];
        for k = 1:K
            if i < out.iGrab(k),         c = out.tasks(k).pick;
            elseif i <= out.iRelease(k), c = out.P(i, :);
            else,                        c = out.tasks(k).place;
            end
            H.C(:, k, i) = c(:);
        end
    end
    H.tit = cell(N, 1);
    for i = 1:N
        H.tit{i} = sprintf('t = %.2f s  |  %s  |  q = [%.0f %.0f %.0f %.0f], g = %.0f', ...
                           out.t(i), out.phase{i}, out.Q(i, 1:4), out.Q(i, 5));
    end

    % ----- robot 3D -----
    H.f = figure('Name', 'Robot Arm 4 DOF - pick and place', 'Color', 'w', ...
                 'Position', [60 60 1350 680]);
    ax = subplot(3, 2, [1 3 5], 'Parent', H.f); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    axis(ax, [-60 360 -260 260 0 320]); view(ax, 40, 25);
    xlabel(ax, 'x_0 (mm)'); ylabel(ax, 'y_0 (mm)'); zlabel(ax, 'z_0 (mm)');
    [X, Y] = meshgrid([-60 360], [-260 260]);
    surf(ax, X, Y, zeros(2), 'FaceColor', [0.85 0.85 0.85], 'EdgeColor', 'none', 'FaceAlpha', 0.5);
    col = lines(K); H.obj = zeros(1, K);
    for k = 1:K
        tk = out.tasks(k);
        plot3(ax, tk.place(1), tk.place(2), 0, 'x', 'Color', col(k, :), 'MarkerSize', 10, 'LineWidth', 2);
        plot3(ax, [tk.place(1) tk.place(1)], [tk.place(2) tk.place(2)], [0 tk.place(3)], ':', 'Color', col(k, :));
        H.obj(k) = plot3(ax, tk.pick(1), tk.pick(2), tk.pick(3), 's', 'MarkerSize', 12, ...
                         'MarkerFaceColor', col(k, :), 'MarkerEdgeColor', 'k');
    end
    H.arm = plot3(ax, nan, nan, nan, '-o', 'Color', [0.15 0.15 0.15], 'LineWidth', 3, ...
                  'MarkerSize', 5, 'MarkerFaceColor', [0.9 0.5 0.1]);
    H.f1  = plot3(ax, nan, nan, nan, '-', 'Color', [0.8 0 0], 'LineWidth', 3);
    H.f2  = plot3(ax, nan, nan, nan, '-', 'Color', [0.8 0 0], 'LineWidth', 3);
    H.ttl = title(ax, '');
    if H.useAL
        H.trail = animatedline(ax, 'Color', [0.2 0.4 1], 'LineWidth', 1);
    else
        H.trail = plot3(ax, nan, nan, nan, '-', 'Color', [0.2 0.4 1], 'LineWidth', 1);
    end

    % ----- 3 do thi -----
    H.data = {out.Q, out.Qd, out.P};
    labs = {{'q1', 'q2', 'q3', 'q4', 'g'}, {'dq1', 'dq2', 'dq3', 'dq4', 'dg'}, {'x', 'y', 'z'}};
    ylab = {'goc (deg)', 'toc do (deg/s)', 'TCP (mm)'};
    ttl  = {'Goc khop', 'Toc do khop (doan thang: tu Jacobian)', 'Vi tri TCP (khung de)'};
    cc = lines(5);
    H.L = cell(1, 3); H.cur = zeros(1, 3);
    for m = 1:3
        a2 = subplot(3, 2, 2*m, 'Parent', H.f); hold(a2, 'on'); grid(a2, 'on'); box(a2, 'on');
        D = H.data{m}; lo = min(D(:)); hi = max(D(:)); pad = 0.08*max(hi - lo, 1);
        axis(a2, [0 tEnd lo - pad hi + pad]);
        H.L{m} = cell(1, size(D, 2)); hh = zeros(1, size(D, 2));
        for c = 1:size(D, 2)
            if H.useAL
                H.L{m}{c} = animatedline(a2, 'Color', cc(c, :), 'LineWidth', 1.3);
                hh(c) = plot(a2, nan, nan, 'Color', cc(c, :), 'LineWidth', 1.3);   % chi cho chu thich
            else
                H.L{m}{c} = plot(a2, nan, nan, 'Color', cc(c, :), 'LineWidth', 1.3); hh(c) = H.L{m}{c};
            end
        end
        H.cur(m) = plot(a2, [0 0], [lo - pad hi + pad], 'r-', 'LineWidth', 1);
        ylabel(a2, ylab{m}); title(a2, ttl{m});
        legend(a2, hh, labs{m}, 'Location', 'eastoutside');
        if m == 3, xlabel(a2, 't (s)'); end
    end
    H.last = 0;                                % mau cuoi cung da them vao do thi
    H = localDraw(H, out, 1);
end

function H = localDraw(H, out, i)
% ve trang thai tai mau i: chi set() du lieu da tinh san -> rat nhanh
    O = H.O(:, :, i); A = H.A(:, :, i); B = H.B(:, :, i);
    set(H.arm, 'XData', O(1, :), 'YData', O(2, :), 'ZData', O(3, :));
    set(H.f1, 'XData', A(1, :), 'YData', A(2, :), 'ZData', A(3, :));
    set(H.f2, 'XData', B(1, :), 'YData', B(2, :), 'ZData', B(3, :));
    for k = 1:numel(H.obj)
        set(H.obj(k), 'XData', H.C(1, k, i), 'YData', H.C(2, k, i), 'ZData', H.C(3, k, i));
    end
    set(H.ttl, 'String', H.tit{i});
    % chi them phan moi cua do thi va vet TCP (lay mau 50 Hz)
    if i > H.last
        idx = (H.last + 1):i;
        idx = idx(mod(idx - 1, H.dec) == 0 | idx == i);
        if H.useAL
            if ~isempty(idx)
                addpoints(H.trail, out.P(idx, 1), out.P(idx, 2), out.P(idx, 3));
                for m = 1:3
                    D = H.data{m};
                    for c = 1:size(D, 2), addpoints(H.L{m}{c}, out.t(idx), D(idx, c)); end
                end
            end
        else
            sel = [1:H.dec:i, i];
            set(H.trail, 'XData', out.P(sel, 1), 'YData', out.P(sel, 2), 'ZData', out.P(sel, 3));
            for m = 1:3
                D = H.data{m};
                for c = 1:size(D, 2), set(H.L{m}{c}, 'XData', out.t(sel), 'YData', D(sel, c)); end
            end
        end
        H.last = i;
    end
    for m = 1:3, set(H.cur(m), 'XData', out.t(i)*[1 1]); end
    if H.isOct, drawnow; else, drawnow limitrate; end   % MATLAB: toi da ~20 khung/s, khong chan
end

function localPlayClock(H, out, speed)
% chi MATLAB: moi khung lay mau ung voi dong ho that (bo qua mau neu can) -> khong bao gio cham
    N = numel(out.t); t0 = tic;
    while true
        k = find(out.t <= toc(t0) * speed, 1, 'last');
        if isempty(k), k = 1; end
        if k > H.last || k == N, H = localDraw(H, out, k); end
        if k >= N, break; end
        pause(0.005);
    end
    if ~H.isOct, drawnow; end
end

function localPlaySim(H, out, mdl, speed)
% Simscape chay real-time pacing; cua so MATLAB luon ve dung THOI GIAN MO PHONG hien tai
% cua Simscape -> robot Mechanics Explorer, robot que va do thi khop nhau, khong troi lech.
    N = numel(out.t);
    oldPace = ''; oldRate = '';
    try
        oldPace = get_param(mdl, 'EnablePacing'); oldRate = get_param(mdl, 'PacingRate');
        set_param(mdl, 'EnablePacing', 'on', 'PacingRate', num2str(speed));
    catch
        warning('Ban Simulink nay khong co Simulation Pacing: Simscape se chay nhanh hon thoi gian thuc.');
    end
    fprintf('Dang bien dich %s ... Mechanics Explorer se mo: dat no canh cua so do thi.\n', mdl);
    set_param(mdl, 'SimulationCommand', 'start');           % khong chan MATLAB
    t0 = tic;
    while strcmp(get_param(mdl, 'SimulationStatus'), 'stopped') && toc(t0) < 5, pause(0.02); end
    ts = 0;
    while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
        ts = get_param(mdl, 'SimulationTime');
        k = find(out.t <= ts, 1, 'last');
        if ~isempty(k) && k > H.last
            H = localDraw(H, out, min(k, N));
        else
            pause(0.005);                                    % nhuong CPU cho Simulink
        end
    end
    if ~isempty(oldPace)
        set_param(mdl, 'EnablePacing', oldPace, 'PacingRate', oldRate);
    end
    if ts < out.t(end) - 0.05                                % Simscape dung som -> chan doan
        k = max(1, find(out.t <= ts, 1, 'last'));
        fprintf(2, ['\n!!! Simscape DUNG SOM: t = %.3f s / %.1f s, doan: %s\n' ...
                    '    q = [%s] deg, g = %.1f | toc do = [%s] deg/s\n'], ...
                ts, out.t(end), out.phase{k}, num2str(out.Q(k, 1:4), '%.2f '), out.Q(k, 5), ...
                num2str(out.Qd(k, :), '%.1f '));
    else
        H = localDraw(H, out, N); drawnow;                   %#ok<NASGU>
        fprintf('Xong. Xem lai Simscape: bam Play trong Mechanics Explorer.\n');
    end
end
