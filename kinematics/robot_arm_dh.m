function [T, Ti, P, Tw] = robot_arm_dh(q, g)
% ROBOT_ARM_DH  Dong hoc thuan (DH chuan) cho Robot Arm 4 DOF (kieu EEZYbot)
%   [T, Ti, P, Tw] = robot_arm_dh([q1 q2 q3 q4], g)
%
% HE TRUC THAM CHIEU = HE TRUC CUA SOLIDWORKS, NHIN THEO GOC FRONT:
%   X sang PHAI, Y LEN TREN, Z HUONG RA PHIA NGUOI NHIN.
%   Simscape (Robot_Arm_sim) dung dung he truc nay lam World (da kiem tren file export).
%
%   q  = [q1 q2 q3 q4] (deg), = 0 o TU THE HOME (tu the da luu trong
%        Robot_Arm_main_export.SLDASM; goc Front: de ben TRAI, tay gap chi sang PHAI = +X):
%        q1 : xoay de quanh z0 (= +Y). + = nguoc chieu kim dong ho nhin tu tren xuong
%             -> o goc Front, tay gap quay VAO TRONG man hinh (ra xa nguoi nhin).
%        q2 : servo vai   = thay doi goc nang cang tay tren   (+ = nang len)
%        q3 : servo khuyu = thay doi goc nang CANG TAY (goc tuyet doi nho hinh binh
%             hanh tay quay - thanh noi)                       (+ = nang len)
%        q4 : xoay co tay quanh z5 (= +X o home). + = nhin tu co tay ve dau ngon
%             (theo +X) thay tay gap quay CUNG chieu kim dong ho.
%   g  = goc banh rang tay gap (deg): 0 = mo (48.6 mm), 56 = dong. Mac dinh 0.
%        Ngoai [0, 56] se bi kep lai.
%
%   T  : 4x4, khung TCP {5} trong khung de {0}, don vi mm
%   Ti : cell 1x5, cac khung {1}..{5} trong khung de {0}
%   P  : bang tham so DH da dung (theta d a alpha) - deg / mm
%   Tw : 4x4, khung TCP trong he truc SolidWorks / Simscape World (mm) = Tw0 * T
%
% KHUNG DE {0} (goc tren truc J1, tai mat ban = mat duoi tam de base_7):
%   x0 = +X  (sang PHAI o goc Front, huong tay gap o home)
%   y0 = -Z  (DAM VAO man hinh, ra xa nguoi nhin)
%   z0 = +Y  (LEN TREN, truc xoay de J1)
%   Goc O0 trong toa do SolidWorks: (-93.7475, -11.7157, 174.5669) mm.
%   Tw0 = [1 0 0 -93.7475; 0 0 1 -11.7157; 0 -1 0 174.5669; 0 0 0 1]
%   Diem SolidWorks -> khung {0}: p0 = [1 0 0; 0 0 -1; 0 1 0]*(pW - O0)
%   Khung {0} -> SolidWorks:     pW = [1 0 0; 0 0 1; 0 -1 0]*p0 + O0
%
% CAC TRUC KHOP (o home, theo goc Front):
%   z0 = +Y (len)        : J1 xoay de
%   z1 = z2 = z3 = -Z    : DAM VAO man hinh (vai, khuyu, chot co tay)
%                          -> goc theta duong quanh cac truc nay = CUNG chieu kim dong ho
%                             tren man hinh Front; nang canh tay len = nguoc chieu kim
%                             dong ho, vi vay theta2, theta3 co dau tru truoc q2, q3.
%   z4 = z5 = +X (phai)  : truc xoay co tay;  x4 = x5 = -Y (huong xuong)
%   y5 = -Z (dam vao man hinh) = phuong mo/khep 2 ngon
%
% TCP: diem nam TREN TRUC XOAY CO TAY z5, o giua 2 ma kep (vung rang) cua 2 ngon.
%   (Mat giua cum ngon day 6 mm thap hon truc xoay 1.5 mm, TCP van nam trong ngon.)
%
% BANG DH (ban 3, viet theo goc Front - so lieu khong doi so voi ban goc Back):
%   i | theta_i               | d_i (mm) | a_i (mm) | alpha_i
%   1 | q1                    | 100.387  |   0      | -90
%   2 | -q2 - 49.770          |   2.500  | 125.000  |   0
%   3 | (q2 - q3) + 95.282    |   0      | 125.000  |   0
%   4 | q3 + 44.488  (bi dong)|   0      |   0      | +90
%   5 | q4                    | 140.972  |   0      |   0
%   O home (q = 0): theta = [0, -49.770, 95.282, 44.488, 0] deg
%     - theta2 = -49.770: x2 quay NGUOC chieu kim dong ho 49.77 deg tu x1 (=+X)
%       -> cang tay tren chi len, cheo sang phai (goc nang 49.77 deg)
%     - theta3 = +95.282: x3 quay CUNG chieu kim dong ho 95.28 deg tu x2
%       -> cang tay chui xuong 45.51 deg, chi sang phai
%     - theta4 = +44.488, alpha4 = +90: x4 huong xuong, z4 = +X
%   d1 = 100.387: mat ban -> truc vai (len theo +Y).
%   d2 = 2.5 mm doc z1 (= -Z, DAM VAO man hinh): ca canh tay (2 tam cang tay tren,
%     2 tam cang tay, 2 tam co tay) va truc xoay co tay nam sau truc de J1 2.5 mm
%     (CAD: truc J1 o Z = 174.567, truc xoay co tay o Z = 172.067). O3 trung O4.
%   a2 = a3 = 125: khoang cach tam lo vai-khuyu va khuyu-chot co tay.
%   d5 = 140.972 mm: chot co tay -> TCP khi tay gap MO (g = 0). Theo do mo:
%     d5(g) = 140.972 + 30*(sin(30+g) - 0.5); g = 56 -> 155.899 mm.
%
% Hang 4 (theta4) la khop BI DONG: hinh binh hanh giu co tay luon nam ngang.
%   Robot co 4 khop dieu khien (q1..q4) nhung chuoi DH co 5 hang.
%
% Kiem chung voi SolidWorks (sai so TCP <= 0.005 mm, sai so huong 0.0 deg):
%   q                 g |  TCP trong {0}              | TCP trong SolidWorks (X,Y,Z)
%   [0 0 0 0]         0 |  [309.299   2.500 106.644]  | [215.551  94.928 172.067]
%   [20 10 -10 -30]   0 |  [257.264  96.297 105.357]  | [163.517  93.642  78.270]
%   [20 -5 0 -30]     0 |  [297.318 110.875  99.245]  | [203.570  87.529  63.692]
%   (0.004 mm la do truc xoay co tay trong CAD cao hon truc chot co tay 0.005 mm;
%    dat a4 = -0.005 neu muon khop CAD den micromet.)
%   Muon TCP dung tam ma kep (thap hon truc 1.5 mm): them a5 = 1.5.
%
% KHOP DIEU KHIEN <-> SERVO:
%   q1 : servo de    Servo_Mg995-1 <-> horn-2   (J1, truc dung)
%   q2 : servo vai   Servo_Mg995-2 -> horn-3 -> cang tay tren
%   q3 : servo khuyu Servo_Mg995-3 -> horn-5 -> tay quay -> thanh noi (1:1)
%   q4 : servo co tay Servo_Mg995-4 <-> horn tron
%   g  : servo gap   Servo_Mg995-5 -> horn-6 -> banh rang A (banh B quay -g)
% SIMSCAPE (Robot_Arm_sim, robot_arm_simscape_setup ban 9): dau + goc home da doi san
%   (RA.sgn, RA.q0) -> dua thang q = [q1 q2 q3 q4 g] qua robot_arm_traj (diem den) hoac
%   robot_arm_traj_samples (quy dao lay mau, vd. pick and place).
% BO DONG HOC DI KEM: robot_arm_fk_fast (FK dong), robot_arm_ik (IK atan2),
%   robot_arm_ik_dls (IK so), robot_arm_jacobian, robot_arm_transforms (A_i, T_0i),
%   robot_arm_pick_place, robot_arm_kin_test (kiem tra tat ca).
% GIOI HAN (da quet va cham): |q1|<=90, |q2|<=60, |q3|<=60, |q3-q2|<=60, |q4|<=90,
%   0<=g<=56, co tay cao >= 65 mm so voi mat ban (xem robot_arm_q_ok.m).

if nargin < 2, g = 0; end
g = min(max(g, 0), 56);          % limit tay gap 0..56 deg
q = q(:).';
d1  = 100.3867;      % mat ban -> truc vai J2
d2  = 2.5;           % doc z1 (= -Z): canh tay nam sau truc J1 2.5 mm (dam vao man hinh Front)
a2  = 125.0;         % vai -> khuyu
a3  = 125.0;         % khuyu -> chot co tay
d4  = 0;             % O3 trung O4: truc xoay co tay cat truc chot co tay
a4  = 0.0;
d5  = 140.9718 + 30*(sind(30 + g) - 0.5);   % chot co tay -> TCP doc z5 (= 140.972 khi g = 0)
a5  = 0;             % TCP nam tren truc xoay co tay
th2_0 =  49.7700;    % goc nang cang tay tren o home
th3_0 = -95.2821;    % goc khuyu tuong doi o home (cang tay nang -45.5121)

th1 = q(1);
th2 = -(q(2) + th2_0);              % = -q2 - 49.770
th3 = -((q(3) - q(2)) + th3_0);     % = (q2 - q3) + 95.282
th4 = -(th2 + th3) + 90;            % bi dong: = q3 + 44.488
th5 = q(4);

P = [th1  d1  0  -90;
     th2  d2  a2  0;
     th3  0   a3  0;
     th4  d4  a4  90;
     th5  d5  a5  0];

T = eye(4); Ti = cell(1,5);
for i = 1:5
    T = T * dhStd(P(i,1), P(i,2), P(i,3), P(i,4));
    Ti{i} = T;
end
Tw0 = [1 0 0 -93.7475; 0 0 1 -11.7157; 0 -1 0 174.5669; 0 0 0 1];   % {0} -> SolidWorks
Tw  = Tw0 * T;
end

function A = dhStd(th, d, a, al)
ct = cosd(th); st = sind(th); ca = cosd(al); sa = sind(al);
A = [ct -st*ca  st*sa a*ct;
     st  ct*ca -ct*sa a*st;
     0   sa     ca    d;
     0   0      0     1];
end
