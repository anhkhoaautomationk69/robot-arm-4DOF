function [J, Jt, info] = robot_arm_jacobian(q, g, frame)
% ROBOT_ARM_JACOBIAN  Ma tran Jacobian cua Robot Arm 4 DOF (tu bang DH robot_arm_dh).
%   [J, Jt, info] = robot_arm_jacobian(q, g)            q = [q1 q2 q3 q4] (deg), g (deg)
%   [J, Jt, info] = robot_arm_jacobian(q, g, 'world')   bieu dien trong he SolidWorks/Simscape
%
%   J  : 6x4 Jacobian HINH HOC cua TCP theo 4 bien khop dieu khien:
%          [v; w] = J * dq        v (mm/s), w (rad/s), dq (RAD/s)
%        (muon dung dq theo deg/s: v = J * deg2rad(dq_deg))
%   Jt : 4x4 Jacobian NHIEM VU (task) cho 4 bien robot dieu khien duoc doc lap:
%          [vx; vy; vz; dpsi] = Jt * dq,   psi = goc xoay co tay (= q4)
%        Jt = [Jv(:,1:4); 0 0 0 1]. Dung cho van toc khop dq = Jt \ [v; dpsi] va IK so.
%   info: .J5      6x5 Jacobian theo 5 goc DH theta (truoc khi doi bien)
%         .M       5x4 ma tran d(theta)/d(q)
%         .detJv   det cua Jv 3x3 (cot q1..q3). Cong thuc dong:
%                  detJv = -r * a2 * a3 * sin(e3 - e2)   (r = tam voi ngang cua TCP)
%         .manip   do kha thao Yoshikawa = |detJv| (mm^3/rad^3)
%         .cond    so dieu kien cua Jv 3x3 (cang lon cang gan suy bien)
%         .sigma   gia tri ky di cua Jv 3x3
%         .singular true neu gan suy bien (cond > 1e3)
%
% CACH TINH (Jacobian hinh hoc chuan, Spong / Craig / Corke):
%   1) Tu robot_arm_dh lay khung {0}..{5}. Voi khop quay i (truc z_{i-1}, goc O_{i-1}):
%        J5(:, i) = [ z_{i-1} x (p_TCP - O_{i-1}) ;  z_{i-1} ]
%   2) Bang DH co 5 goc theta nhung chi 4 bien dieu khien (theta4 bi dong):
%        theta1 = q1, theta2 = -q2 - 49.77, theta3 = q2 - q3 + 95.282,
%        theta4 = q3 + 44.488, theta5 = q4
%      => d(theta)/dq = M = [1 0 0 0; 0 -1 0 0; 0 1 -1 0; 0 0 1 0; 0 0 0 1]
%      => J = J5 * M   (quy tac day chuyen)
%   Kiem tra: robot_arm_kin_test so J voi sai phan huu han cua robot_arm_fk_fast.
%
% SUY BIEN: detJv = 0 khi (a) r = 0 (TCP tren truc J1) hoac (b) sin(e3 - e2) = 0 (canh
%   tay duoi thang / gap sat). Trong vung robot_arm_q_ok: |q3 - q2| <= 60 nen
%   e3 - e2 = q3 - q2 - 95.28 thuoc [-155, -35] deg va r >= ~190 mm -> KHONG suy bien.

    if nargin < 2 || isempty(g), g = 0; end
    if nargin < 3, frame = 'base'; end
    [T, Ti] = robot_arm_dh(q(1:4), g);
    p = T(1:3, 4);

    J5 = zeros(6, 5);
    z = [0; 0; 1]; o = [0; 0; 0];                  % khung {0}
    for i = 1:5
        J5(:, i) = [cross(z, p - o); z];
        z = Ti{i}(1:3, 3); o = Ti{i}(1:3, 4);
    end
    M = [1 0 0 0; 0 -1 0 0; 0 1 -1 0; 0 0 1 0; 0 0 0 1];
    J = J5 * M;

    if strcmpi(frame, 'world')
        R = [1 0 0; 0 0 1; 0 -1 0];                % quay {0} -> SolidWorks (Tw0)
        J = [R * J(1:3, :); R * J(4:6, :)];
    end
    Jt = [J(1:3, :); 0 0 0 1];

    if nargout > 2
        Jv = J(1:3, 1:3);
        s  = svd(Jv);
        info.J5 = J5; info.M = M;
        info.detJv = det(Jv);
        info.manip = abs(info.detJv);
        info.sigma = s;
        info.cond  = s(1) / max(s(end), eps);
        info.singular = info.cond > 1e3;
    end
end
