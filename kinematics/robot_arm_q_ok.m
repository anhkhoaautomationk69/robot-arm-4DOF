function [ok, why] = robot_arm_q_ok(q, SIGN_J3)
% ROBOT_ARM_Q_OK  Kiem tra mot bo goc khop co nam trong vung khong va cham.
%   q = [q1 q2 q3 q4 qg] (deg), tinh tu HOME MOI (tu the goc Back, q = 0),
%   cung quy uoc voi robot_arm_dh.m.
%   SIGN_J3 = +1 neu dat q2 = q3 = +20 trong Mechanics Explorer ma ca canh tay
%   quay cung nhau (goc khuyu khong doi); = -1 neu cang tay quay nguoc lai.
%
% Vung da kiem tra trong SolidWorks:
%   |q1| <= 90, |q2| <= 60, |q3| <= 60, |q3 - SIGN_J3*q2| <= 60,
%   |q4| <= 90, 0 <= qg <= 56 (GRIP_SIGN = +1).
% Mat ban: truc xoay co tay phai cao >= 65 mm so voi mat ban (goc servo gap
%   cach truc xoay ~62 mm, quet thanh vong tron khi xoay q4). Chieu cao tinh
%   theo DH: hW = 100.3867 + 125*sind(49.770 + q2) + 125*sind(-45.512 + q3).
%   Vi du q2 = -60, q3 = -60 -> hW = -42 mm (dam xuong ban) -> bi loai.

    if nargin < 2, SIGN_J3 = 1; end
    q = q(:)'; why = '';
    lim = [90 60 60 90];
    for k = 1:4
        if abs(q(k)) > lim(k)
            why = sprintf('q%d = %.1f vuot +-%d', k, q(k), lim(k)); ok = false; return;
        end
    end
    if abs(q(3) - SIGN_J3*q(2)) > 60
        why = sprintf('|q3 - q2| = %.1f > 60 (khuyu gap/duoi qua muc)', abs(q(3) - SIGN_J3*q(2)));
        ok = false; return;
    end
    hW = 100.3867 + 125*sind(49.770 + q(2)) + 125*sind(-45.512 + SIGN_J3*q(3));
    if hW < 65
        why = sprintf('co tay cao %.1f mm < 65 mm (tay gap cham mat ban)', hW);
        ok = false; return;
    end
    if numel(q) >= 5 && (q(5) < 0 || q(5) > 56)
        why = sprintf('qg = %.1f ngoai [0, 56]', q(5)); ok = false; return;
    end
    ok = true;
end
