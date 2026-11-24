%% J5 CYCLOIDAL DRIVE - DESIGN CALCULATION v2 (compact NEMA17 drive)
% Wrist pitch joint. Rotating housing = output, faceplate + carrier + M5 output pins fixed.
% 2x 6807 (35x47x7) housing | 2x 6702 (15x21x4) eccentric | 2x 608 (8x22x7) shaft ends | Zp=20 / Zd=19
% v2 changes vs v1:
%   - ring pins dia 4.5 (was 5), disc thickness 5.0 (was 4.75)
%   - shaft-end bearings 608 (was 6001), eccentric shaft printed PLA (was 6061 Al)
%   - axial stack (output-pin span, 6807 spacing, shaft span, disc positions) now derived from parts
%   - 6702 load = ring-pin resultant + output-pin resultant (v1 ignored output pins), swept over phase
%   - 6807 couple uses ring-pin resultant on housing (v1 used eccentric bearing force)
%   - NEW: shaft bending + torsion stress, shaft deflection vs e, 608 static check, axial clearance in summary
%   - NEW: back-driven stall torque printed (T_hold*i/eta) - set use_backdrive = true to design for it
% SI units (m, N, kg, s, Pa). Section 14 gives MAX ALLOWABLE loads.
clear; clc;

% 0. GIVEN
% Cycloid geometry
Zp     = 20;          % ring pins
Zd     = 19;          % disc lobes
Rp     = 24e-3;       % ring pin circle RADIUS (PCD 48)
rp     = 2.25e-3;     % ring pin radius (dia 4.5 hardened dowel)
L_rp   = 10e-3;       % ring pin length  <-- MEASURE: 2 discs + gap now = 10.5 mm
e      = 0.75e-3;     % eccentricity
t_d    = 5.0e-3;      % disc thickness (each)
n_d    = 2;           % discs, 180 deg phased
gap_d  = 0.5e-3;      % spacer between discs
rr_prof= rp + 0.1e-3; % pin radius used in disc profile (0.1 mm clearance) - disc MUST be cut for dia 4.5
c_ax   = 0.5e-3;      % axial clearance disc stack <-> faceplate/carrier (each side)
L_stack= n_d*t_d + gap_d;   % disc stack length

% Housing
D_bore  = 47e-3;      % housing bore (= 6807 OD)
D_house = 54e-3;      % housing OD as modelled
w_min   = 1.0e-3;     % min printed wall [m]

% Output pins (bare M5 SHCS, threads in contact)
Zw    = 6;            % no. of output pins
Rw    = 15e-3;        % output pin circle RADIUS (PCD 30)
d_w   = 4.019e-3;     % bending dia = M5 minor dia
d_sl  = 4.83e-3;      % contact dia = measured M5 major dia
D_hole= 6.5e-3;       % disc output hole = 4.83 + 2e + 0.15 -> 6.5
f_thr = 0.5;          % bare thread crests: ~50% real bearing area vs smooth pin (ASSUMED)
D_bclr= 5.0e-3;       % bolt clearance hole in faceplate/carrier boss
D_ins = 7.0e-3;       % M5 heat-set insert OD
pin_support = 'simple';   % bolt clamped faceplate <-> carrier plate
a_w   = 6e-3;         % (cantilever only)
L_w   = 2*c_ax + L_stack; % span boss face -> carrier face

% Eccentric shaft (printed PLA, 5 mm motor shaft bore, 6702 lobes dia 15, 608 seats dia 8)
d_lobe = 15e-3;       % 6702 bore
D_ecc  = 21e-3;       % 6702 OD = disc centre bore
d_sh   = 8e-3;        % smallest shaft OD (608 seat) - used over the whole span (conservative)
d_sh_i = 5e-3;        % motor shaft bore (hollow section)
E_sh   = 3.0e9;       % printed PLA
D_se   = 22e-3;       % shaft-end bearing OD (608)
B_se   = 7e-3;        % shaft-end bearing width (608)
L_sh   = B_se + 2*c_ax + L_stack;       % 608 centre-to-centre
x_c1   = B_se/2 + c_ax + t_d/2;         % disc 1 mid-plane from 608 #1 centre
x_c2   = x_c1 + t_d + gap_d;            % disc 2 mid-plane
sig_shaft_allow = 20e6;                 % printed PLA shaft, layer-limited + creep (ASSUMED)
% NOTE: if the steel motor shaft runs through the full eccentric, it carries most of the bending
%       and this check is very conservative.

% Materials
E_pl   = 3.0e9;  nu_pl = 0.36;   % Sunlu PLA 2.0 (printed, ~3 GPa)
rho_pl = 1240;
infill = 0.20;
f_wall = 0.40;                    % solid wall/skin volume fraction
sig_contact_allow = 45e6;         % PLA Hertz allowable (ASSUMED)
sig_bear_allow    = 25e6;         % PLA crush allowable (projected area, ASSUMED)
E_st = 200e9;   nu_st = 0.30;
Sy_bolt = 640e6;                  % 8.8 bolt
SF_req_bolt = 2.0;
s0_req = 2.0;                     % required static bearing SF

% Bearings (C / C0 [N])
derate = 0.7;
C_6702 = 0.94e3*derate;  C0_6702 = 0.59e3*derate;   % generic catalogue (NSK/ZWZ) - verify your brand
C_608  = 3.45e3*derate;  C0_608  = 1.37e3*derate;   % SKF 608
C_6807 = 4.36e3*derate;  C0_6807 = 3.35e3*derate;   % SKF 61807
B_6807 = 7e-3;
a_6807 = B_6807 + 2*c_ax + L_stack;   % 6807 centre-to-centre

% J5 load case: wrist pitch, link horizontal (worst case)
m_w5   = 0.60;        % J6 motor + J6 gearbox + gripper [kg]
L_w5   = 0.06;        % their COM from J5 axis [m]
m_pl   = 1.0;         % payload [kg]
L_pl   = 0.12;        % payload from J5 axis [m]
z_off  = 25e-3;       % axial offset: link load plane -> 6807 pair centre

% Motor / motion
T_hold = 0.65;        % NEMA17 holding torque [Nm]
T_pull = 0.45;        % pull-out at ~100 rpm, TMC2209 @ 24 V
J_m    = 8.0e-6;      % rotor inertia [kg m^2]
eta    = 0.80;        % gearbox efficiency
w_out_deg = 30;       % max output speed [deg/s]
t_acc  = 0.20;        % accel time [s]
T_fric = 0.10;        % output friction torque [Nm]
zeta   = 0.03;        % damping ratio
backlash_arcmin = 10; % upper bound
k_struct_factor = 0.5;% printed housing/carrier compliance knock-down
f_n_min = 10;         % min natural frequency for a wrist [Hz]
use_backdrive = false;% true: design to T_hold*i/eta (external load back-drives a holding motor)

g = 9.81;

% 1. GEOMETRY / PACKAGING CHECKS
R_tip  = Rp - rr_prof + e;   R_root = Rp - rr_prof - e;
w1 = Rw - D_hole/2 - D_ecc/2;             % bore -> hole wall
w2 = R_root - Rw - D_hole/2;              % hole -> root wall
ax_cl = L_rp - L_stack;                   % ring pin length vs disc stack
K1 = e*Zp/Rp;
w_house = D_house/2 - (Rp + rp);          % wall behind ring pins
pin_gap = 2*pi*Rp/Zp - 2*rp;              % web between pin grooves
orbit_cl= D_bore/2 - (R_tip + e);         % disc max reach vs housing bore
bolt_6807 = 35e-3/2 - (Rw + D_bclr/2);    % bolt edge vs 6807 inner seat (r = 17.5)
bolt_se   = (Rw - max(D_bclr,D_ins)/2) - D_se/2;   % bolt/insert vs 608 seat
w_ecc = d_lobe/2 - d_sh_i/2 - e;          % motor-bore wall in eccentric lobe
w_seat= d_sh/2 - d_sh_i/2;                % motor-bore wall under 608 seat

% Undercut: min convex radius of the pitch curve must exceed rr_prof
tt = linspace(0,2*pi,200001);
dx = -Rp*sin(tt) + e*Zp*sin(Zp*tt);       dy =  Rp*cos(tt) - e*Zp*cos(Zp*tt);
ddx= -Rp*cos(tt) + e*Zp^2*cos(Zp*tt);     ddy= -Rp*sin(tt) + e*Zp^2*sin(Zp*tt);
kap = (dx.*ddy - dy.*ddx)./(dx.^2 + dy.^2).^1.5;
rho_pitch = min(1./kap(kap>0));

fprintf('--- 1. Geometry ---\n disc tip/root dia = %.2f / %.2f mm | K1 = %.3f | rho_min pitch = %.2f mm (> rr %.2f)\n', ...
        2*R_tip*1e3, 2*R_root*1e3, K1, rho_pitch*1e3, rr_prof*1e3);
fprintf(' hole dia = %.2f mm | wall bore-hole = %.2f mm | wall hole-root = %.2f mm (want > %.1f)\n', ...
        D_hole*1e3, w1*1e3, w2*1e3, w_min*1e3);
fprintf(' housing wall behind pins = %.2f mm | pin web = %.2f mm | orbit clearance = %.2f mm\n', ...
        w_house*1e3, pin_gap*1e3, orbit_cl*1e3);
fprintf(' bolt -> 6807 seat = %.3f mm | bolt/insert -> 608 seat = %.2f mm | eccentric wall = %.2f mm | 608 seat wall = %.2f mm\n', ...
        bolt_6807*1e3, bolt_se*1e3, w_ecc*1e3, w_seat*1e3);
fprintf(' ring pin axial clearance = %.2f mm | stack = %.1f mm | spans: out pin %.1f, 6807 %.1f, 608 %.1f mm\n', ...
        ax_cl*1e3, L_stack*1e3, L_w*1e3, a_6807*1e3, L_sh*1e3);

% 2. KINEMATICS
i_g   = Zp/(Zp-Zd);
w_out = deg2rad(w_out_deg);
n_in  = w_out*i_g*60/(2*pi);
fprintf('--- 2. Kinematics ---\n i = %.0f | input = %.0f rpm\n', i_g, n_in);

% 3. J5 LOAD (gravity torque on the joint axis)
J_L    = m_w5*L_w5^2 + m_pl*L_pl^2;
T_grav = g*(m_w5*L_w5 + m_pl*L_pl);
F_r    = g*(m_w5 + m_pl);
M_tilt = F_r*z_off;
J_ratio= J_L/i_g^2/J_m;
fprintf('--- 3. Load ---\n J_L = %.4f kg m^2 | inertia ratio = %.1f:1 | T_grav = %.2f Nm | F_r = %.1f N | M_tilt = %.2f Nm\n', ...
        J_L, J_ratio, T_grav, F_r, M_tilt);

% 4. TORQUE
alpha = w_out/t_acc;
T_out = T_grav + J_L*alpha + T_fric;
T_mot = T_out/(i_g*eta) + J_m*alpha*i_g;
T_fwd = T_hold*i_g*eta;          % motor drives into a stall
T_bck = T_hold*i_g/eta;          % external load back-drives the holding motor until it slips
if use_backdrive, T_des = T_bck; else, T_des = T_fwd; end
fprintf('--- 4. Torque ---\n alpha = %.2f rad/s^2 | T_out = %.2f Nm | T_motor = %.3f Nm | SF pull-out = %.2f\n', ...
        alpha, T_out, T_mot, T_pull/T_mot);
fprintf(' stall torque at output: driving %.2f Nm | back-driven %.2f Nm | design T_des = %.2f Nm\n', T_fwd, T_bck, T_des);

% 5. RING PIN + OUTPUT PIN FORCES (per disc)
% Ring: contact normal of pin i passes through pitch point P = (e Zp, 0); disc centre (e,0)
%       l_i = lever about disc centre ; F_i = Fmax l_i/l_max ; T_d = sum F_i l_i
% Output: hole centre = pin centre + (e,0) -> every contact force on disc acts along -x,
%       active where it opposes ring torque (sin th < 0), Q_j = Q_max |sin th_j|
% Eccentric (6702) load = -(ring resultant + output resultant), worst over output-pin phase
T_d  = T_des/n_d*1.1;                      % 1.1 = load-sharing factor between discs
phi  = (0:Zp-1)'*2*pi/Zp;
Pin  = Rp*[cos(phi) sin(phi)];
nvec = [e*Zp 0] - Pin;   nvec = nvec./sqrt(sum(nvec.^2,2));
rel  = Pin - [e 0];
l    = rel(:,1).*nvec(:,2) - rel(:,2).*nvec(:,1);
act  = l > 1e-9;
Fmax = T_d/sum(l(act).^2/max(l(act)));
F    = zeros(Zp,1);  F(act) = Fmax*l(act)/max(l(act));
F_ring = sum(F.*nvec,1);                   % ring-pin resultant on disc
ph = linspace(0,2*pi/Zw,361);  F_ecc = 0;  Q_max = 0;
for p = ph
    th = (0:Zw-1)'*2*pi/Zw + p;
    s  = -sin(th);  s(s<0) = 0;            % active output pins
    Qm = T_d/(Rw*sum(s.^2));
    F_outp = [-Qm*sum(s) 0];
    Fe = norm(F_ring + F_outp);
    if Fe > F_ecc, F_ecc = Fe; end
    if Qm > Q_max, Q_max = Qm; end
end
fprintf('--- 5. Ring/output pins ---\n T/disc = %.2f Nm | Fmax = %.0f N (approx %.0f) | loaded pins = %d\n', ...
        T_d, Fmax, 4*T_d/(K1*Zd*Rp), nnz(act));
fprintf(' ring resultant = %.0f N | F on 6702 (ring + output pins, worst phase) = %.0f N\n', norm(F_ring), F_ecc);

% 6. HERTZ CONTACT pin-disc (real disc curvature at each contact point)
t   = linspace(0,2*pi,20001);
psi = atan(sin((1-Zp)*t)./(Rp/(e*Zp) - cos((1-Zp)*t)));
xd  =  Rp*cos(t) - rr_prof*cos(t+psi) - e*cos(Zp*t) + e;
yd  = -Rp*sin(t) + rr_prof*sin(t+psi) + e*sin(Zp*t);
dxd = gradient(xd,t); dyd = gradient(yd,t);
kd  = (dxd.*gradient(dyd,t) - dyd.*gradient(dxd,t))./(dxd.^2+dyd.^2).^1.5;
sgn = sign(sum(xd(1:end-1).*diff(yd) - yd(1:end-1).*diff(xd)));
Estar = 1/((1-nu_st^2)/E_st + (1-nu_pl^2)/E_pl);
p_pin = zeros(Zp,1); Rst_pin = inf(Zp,1);
for k = find(act)'
    c = Pin(k,:) + rp*nvec(k,:);
    [~,j] = min((xd-c(1)).^2 + (yd-c(2)).^2);
    rho = 1/(sgn*kd(j));                   % + convex, - concave
    Rst_pin(k) = 1/(1/rp + 1/rho);
    p_pin(k) = sqrt(F(k)*Estar/(pi*t_d*Rst_pin(k)));
end
[p_max,kp] = max(p_pin);
Rstar = Rst_pin(kp);
b_h   = sqrt(4*F(kp)*Rstar/(pi*t_d*Estar));
SF_contact = sig_contact_allow/p_max;
fprintf('--- 6. Contact ---\n worst pin #%d: F = %.0f N | R* = %.2f mm | b = %.3f mm | p_max = %.1f MPa | SF = %.2f\n', ...
        kp, F(kp), Rstar*1e3, b_h*1e3, p_max/1e6, SF_contact);

% 7. RING PIN GROOVE (housing)
h_gr  = (Rp + rp) - D_bore/2;
beta  = acosd((rp-h_gr)/rp);
rhat  = Pin./sqrt(sum(Pin.^2,2));
gam   = acosd(sum(-nvec.*rhat,2));
gam_max = max(gam(act));
sig_gr = 4*Fmax/(pi*2*rp*t_d);
SF_gr  = sig_bear_allow/sig_gr;
fprintf('--- 7. Housing groove ---\n depth = %.2f mm | half wrap = %.1f deg | max force angle = %.1f deg | crush = %.2f MPa | SF = %.1f\n', ...
        h_gr*1e3, beta, gam_max, sig_gr/1e6, SF_gr);

% 8. OUTPUT PINS (bare M5)
% simple support, conservative centre load: M = Q L/4, delta = Q L^3/(48EI)
I_w   = pi*d_w^4/64;
if strcmp(pin_support,'cantilever')
    M_w = Q_max*a_w;   k_w = 3*E_st*I_w/a_w^3;
else
    M_w = Q_max*L_w/4; k_w = 48*E_st*I_w/L_w^3;
end
dl_w    = Q_max/k_w;
sig_w   = 32*M_w/(pi*d_w^3);
SF_w    = Sy_bolt/sig_w;
sig_hole= Q_max/(d_sl*t_d*f_thr);
SF_hole = sig_bear_allow/sig_hole;
fprintf('--- 8. Output pins ---\n Q_max = %.0f N | bending = %.0f MPa (SF %.1f) | defl = %.2f um | hole crush = %.1f MPa (SF %.2f)\n', ...
        Q_max, sig_w/1e6, SF_w, dl_w*1e6, sig_hole/1e6, SF_hole);

% 9. ECCENTRIC SHAFT (hollow printed PLA)
% Simply supported between 608s, +F at x1, -F at x2 (180 deg discs)
I_sh = pi*(d_sh^4 - d_sh_i^4)/64;
J_sh = 2*I_sh;
yP = @(Fp,a,x) ((x<=a).*(Fp*(L_sh-a).*x.*(L_sh^2-(L_sh-a)^2-x.^2)) + ...
                (x>a ).*(Fp*a.*(L_sh-x).*(L_sh^2-a^2-(L_sh-x).^2)))/(6*L_sh*E_sh*I_sh);
xs   = linspace(0,L_sh,401);
ysh  = yP(F_ecc,x_c1,xs) - yP(F_ecc,x_c2,xs);
y_max= max(abs(ysh));
R_se = F_ecc*(x_c2-x_c1)/L_sh;
M_sh = R_se*max(x_c1, L_sh-x_c2);           % peak bending moment (under a disc)
sig_b= M_sh*(d_sh/2)/I_sh;
tau_t= T_hold*(d_sh/2)/J_sh;                % motor stall torque through shaft
sig_vm = sqrt(sig_b^2 + 3*tau_t^2);
SF_sh  = sig_shaft_allow/sig_vm;
fprintf('--- 9. Shaft ---\n max deflection (stall) = %.1f um (= %.0f%% of e) | 608 load = %.0f N each\n', ...
        y_max*1e6, 100*y_max/e, R_se);
fprintf(' bending = %.1f MPa | torsion = %.1f MPa | von Mises = %.1f MPa | SF = %.2f\n', ...
        sig_b/1e6, tau_t/1e6, sig_vm/1e6, SF_sh);

% 10. BEARINGS
% L10 [h] = (C/P)^3 1e6/(60 n) at OPERATING torque ; s0 = C0/P0 at STALL torque
% 6807 pair: housing couple from ring-pin resultants + link load F_r/2 + M_tilt/a
kT     = T_out/T_des;
F_6702_op = F_ecc*kT;
L10_6702 = (C_6702/F_6702_op)^3*1e6/(60*n_in);     s0_6702 = C0_6702/F_ecc;
L10_608  = (C_608/max(R_se*kT,1))^3*1e6/(60*n_in);  s0_608  = C0_608/max(R_se,1);
F_cpl  = norm(F_ring)*(t_d+gap_d)/a_6807;
P_6807 = F_cpl + F_r/2 + M_tilt/a_6807;
s0_6807 = C0_6807/P_6807;
L10_6807 = (C_6807/(F_cpl*kT + F_r/2 + M_tilt/a_6807))^3*1e6/(60*n_in/i_g);
fprintf('--- 10. Bearings ---\n');
fprintf(' 6702: op load = %.0f N | L10 = %.0f h | stall s0 = %.2f (need %.1f)\n', F_6702_op, L10_6702, s0_6702, s0_req);
fprintf(' 608 : L10 = %.0f h | s0 = %.2f\n', L10_608, s0_608);
fprintf(' 6807: stall load = %.0f N (couple %.0f) | s0 = %.1f | L10 = %.0f h\n', P_6807, F_cpl, s0_6807, L10_6807);

% 11. TORSIONAL STIFFNESS (crude: linearised Hertz, not load dependent)
k_c    = pi/4*Estar*t_d;
k_mesh = sum(k_c*l(act).^2);
k_out  = k_w*Rw^2*Zw/4;
k_gear = n_d/(1/k_mesh + 1/k_out)*k_struct_factor;
k_mot  = T_hold*50*i_g^2;
k_t    = 1/(1/k_gear + 1/k_mot);
fprintf('--- 11. Stiffness [Nm/rad] ---\n mesh = %.0f | output pins = %.0f | gear = %.0f | motor(ref) = %.0f | total = %.0f\n', ...
        k_mesh, k_out, k_gear, k_mot, k_t);

% 12. RINGING
wn = sqrt(k_t/J_L);  fn = wn/(2*pi);  fd = fn*sqrt(1-zeta^2);
ts = 4/(zeta*wn);
f_in = n_in/60;
fprintf('--- 12. Ringing ---\n fn = %.1f Hz | settling = %.2f s | f_in = %.2f Hz\n', fn, ts, f_in);
fprintf(' input rpm band to avoid: %.0f - %.0f rpm | ZV shaper delay = %.3f s\n', 0.8*fn*60, 1.2*fn*60, 1/(2*fd));

% 13. TIP ERROR (at payload radius)
d_wind = T_out/k_t*L_pl;
d_back = backlash_arcmin/60*pi/180*L_pl;
fprintf('--- 13. Tip error @ %.2f m ---\n wind-up = %.3f mm | backlash (%g arcmin) = %.3f mm | total = %.3f mm\n', ...
        L_pl, d_wind*1e3, backlash_arcmin, d_back*1e3, (d_wind+d_back)*1e3);

% 14. MAX ALLOWABLE
% Each limit linear in torque (contact: p ~ sqrt(F) -> T scales with SF^2)
T_lim = [ T_des*SF_contact^2;              % disc contact
          T_des*SF_gr;                     % housing groove
          T_des*SF_w/SF_req_bolt;          % output pin bending
          T_des*SF_hole;                   % disc hole crush
          T_des*s0_6702/s0_req;            % 6702 static
          T_des*s0_608/s0_req;             % 608 static
          T_des*s0_6807/s0_req;            % 6807 static (approx, couple-dominated)
          T_des*SF_sh;                     % PLA shaft (approx, torsion part fixed by motor)
          T_des ];                         % motor stall
names = {'disc contact','housing groove','output pin bend','disc hole crush','6702 static', ...
         '608 static','6807 static','PLA shaft','motor stall'};
[T_allow,kmin] = min(T_lim);
den   = g*L_pl + alpha*L_pl^2;
base  = T_fric + g*m_w5*L_w5 + alpha*m_w5*L_w5^2;
m_pl_T   = (T_allow - base)/den;
T_mot_av = T_pull*i_g*eta - J_m*alpha*i_g^2*eta;
m_pl_mot = (T_mot_av - base)/den;
m_pl_hold= (T_hold*i_g*eta - T_fric - g*m_w5*L_w5)/(g*L_pl);
J_max_fn = k_t/(2*pi*f_n_min)^2;
m_pl_fn  = (J_max_fn - m_w5*L_w5^2)/L_pl^2;
fprintf('--- 14. Max allowable ---\n');
for k = 1:numel(T_lim), fprintf(' %-18s T = %6.2f Nm\n', names{k}, T_lim(k)); end
fprintf(' >> allowable output torque = %.2f Nm (limited by %s)\n', T_allow, names{kmin});
fprintf(' >> max payload at %.2f m: gearbox %.2f kg | motor pull-out %.2f kg | motor hold %.2f kg | fn>%g Hz %.2f kg\n', ...
        L_pl, m_pl_T, m_pl_mot, m_pl_hold, f_n_min, m_pl_fn);

% 15. DISC MASS / UNBALANCE
A   = polyarea(xd-e,yd) - pi*(D_ecc/2)^2 - Zw*pi*(D_hole/2)^2;
m_d = A*t_d*rho_pl*(f_wall + (1-f_wall)*infill);
w_in = n_in*2*pi/60;
M_unb = m_d*e*w_in^2*(t_d+gap_d);
fprintf('--- 15. Disc ---\n mass = %.1f g each | unbalance couple = %.6f Nm\n', m_d*1e3, M_unb);

% SUMMARY
chk = {'Disc walls > w_min',          min(w1,w2) > w_min;
       'Housing wall behind pins',    w_house > w_min;
       'Pin web > w_min',             pin_gap > w_min;
       'Disc orbit clears bore',      orbit_cl > 0.3e-3;
       'No undercut',                 rho_pitch > rr_prof;
       'Ring pin covers disc stack',  ax_cl >= 0;
       'Bolt inside 6807 seat',       bolt_6807 >= -1e-6;
       'Bolt/insert clear 608 seat',  bolt_se > w_min;
       '608 seat wall > w_min',       w_seat > w_min;
       'Motor pull-out SF > 1.5',     T_pull/T_mot > 1.5;
       'Disc contact SF > 1 (stall)', SF_contact > 1;
       'Disc contact OK (operating)', T_des*SF_contact^2 > T_out;
       'Housing groove SF > 1',       SF_gr > 1;
       'Pin seated (gam < beta)',     gam_max < beta;
       'Output pin SF > 2',           SF_w > SF_req_bolt;
       'Disc hole crush SF > 1',      SF_hole > 1;
       'PLA shaft SF > 1 (stall)',    SF_sh > 1;
       'Shaft deflection < 10% e',    y_max < 0.1*e;
       '6702 static s0 > 2',          s0_6702 > s0_req;
       '608 static s0 > 2',           s0_608 > s0_req;
       '6807 static s0 > 2',          s0_6807 > s0_req;
       'fn > f_n_min',                fn > f_n_min;
       'Inertia ratio < 30',          J_ratio < 30};
fprintf('\n===== SUMMARY =====\n');
for k = 1:size(chk,1)
    s = 'FAIL'; if chk{k,2}, s = 'ok'; end
    fprintf(' %-28s %s\n', chk{k,1}, s);
end
