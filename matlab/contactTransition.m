function A = contactTransition(mode,m,ke,delay,md,b,k,dt,bandwidthHz,historySteps)
% Small perturbations about maintained preloaded contact; F_e = -ke*x.
% Force delay is in whole samples. The physical spring acts continuously.
arguments
    mode (1,1) string {mustBeMember(mode,["impedance","admittance"])}
    m (1,1) double {mustBePositive}
    ke (1,1) double {mustBeNonnegative}
    delay (1,1) double {mustBeInteger,mustBeNonnegative}
    md (1,1) double {mustBePositive}
    b (1,1) double {mustBeNonnegative}
    k (1,1) double {mustBeNonnegative}
    dt (1,1) double {mustBePositive}
    bandwidthHz (1,1) double {mustBePositive}
    historySteps (1,1) double {mustBeInteger,mustBeNonnegative} = delay
end
assert(historySteps>=delay);
isAdm = mode=="admittance";
if isAdm
    % Ideal continuous PD position servo; bandwidthHz is its natural frequency.
    wn = 2*pi*bandwidthHz;
    kp = m*wn^2; kd = 2*m*wn;
    plant = [0 1 0; -(ke+kp)/m -kd/m kp/m; 0 0 0];
else
    plant = [0 1 0; -ke/m 0 1/m; 0 0 0];
end
P = expm(dt*plant);
n = 2 + 2*isAdm + historySteps;
start = n-historySteps+1;
A = zeros(n);
% Each column propagates a basis state through one exact sampled interval.
for col=1:n
    state = zeros(n,1); state(col)=1;
    fresh = -ke*state(1);
    force = fresh;
    if delay>0, force=state(start+delay-1); end
    if isAdm
        v = (md*state(4)+dt*(force-k*state(3)))/(md+dt*b+dt^2*k);
        input = state(3)+dt*v;
        A(3:4,col) = [input;v];
    else
        input = (m/md)*(-k*state(1)-b*state(2))+(m/md-1)*force;
    end
    A(1:2,col) = P(1:2,:)*[state(1:2);input];
    if historySteps>0
        A(start:end,col) = [fresh; state(start:end-1)];
    end
end
end
