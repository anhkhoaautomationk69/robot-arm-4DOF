function [T, Tw] = robot_arm_fk_fast(q, g)
% ROBOT_ARM_FK_FAST  Dong hoc thuan dang dong (closed-form) cho Robot Arm 4 DOF.
%   [T, Tw] = robot_arm_fk_fast([q1 q2 q3 q4], g)
%   Cho KET QUA GIONG HET robot_arm_dh (sai khac <= 2e-13 mm tren 20000 tu the ngau
%   nhien) nhung chi can 8 ham luong giac va vai chuc phep nhan, khong nhan 5 ma tran 4x4.
%   Dung khi can goi FK rat nhieu lan (IK lap, Jacobian so, quy hoach quy dao...).
%   Can khung trung gian {1}..{4} hoac bang DH thi dung robot_arm_dh.
%
%   q = [q1 q2 q3 q4] (deg), = 0 o tu the home; g = goc tay gap (deg, 0 = mo), mac dinh 0.
%   T  : 4x4, khung TCP {5} trong khung de {0} (mm)
%   Tw : 4x4, khung TCP trong he SolidWorks / Simscape World (mm)
%
% Vi tay gap luon nam ngang (hinh binh hanh), chuoi DH rut gon thanh:
%   e2 = 49.770 + q2        goc nang canh tay tren
%   e3 = -45.5121 + q3      goc nang cang tay (tuyet doi)
%   r  = a2*cos(e2) + a3*cos(e3) + d5(g)     tam voi theo phuong ngang
%   h  = d1 + a2*sin(e2) + a3*sin(e3)         do cao so voi mat ban
%   p  = [r*c1 - d2*s1;  r*s1 + d2*c1;  h]   (mat phang canh tay quay q1 quanh z0)
%   z5 = [c1; s1; 0]  (truc tay gap nam ngang); x5, y5 quay quanh z5 mot goc q4.

if nargin < 2, g = 0; end
g  = min(max(g, 0), 56);
d1 = 100.3867; d2 = 2.5; a2 = 125; a3 = 125;
d5 = 140.9718 + 30*(sind(30 + g) - 0.5);

e2 = 49.77 + q(2);
e3 = -45.5121 + q(3);
c1 = cosd(q(1)); s1 = sind(q(1));
c4 = cosd(q(4)); s4 = sind(q(4));

r = a2*cosd(e2) + a3*cosd(e3) + d5;
h = d1 + a2*sind(e2) + a3*sind(e3);

T = [ -s4*s1, -c4*s1, c1, r*c1 - d2*s1;
       s4*c1,  c4*c1, s1, r*s1 + d2*c1;
      -c4,     s4,    0,  h;
       0,      0,     0,  1];

if nargout > 1
    Tw = [1 0 0 -93.7475; 0 0 1 -11.7157; 0 -1 0 174.5669; 0 0 0 1] * T;
end
end
