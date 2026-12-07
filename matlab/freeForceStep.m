function [t90,overshoot]=freeForceStep(mode,m,gains,pattern,md,k,dt,hz)
% Unit external force step from rest, including its direct action on the plant.
wn=2*pi*hz; x=[0;0]; z=0; v=0;
equilibrium=1/k;
if mode=="admittance"
    kp=m*wn^2; equilibrium=equilibrium+1/kp;
    P=expm(dt*[0 1 0;-wn^2 -2*wn 1/m;0 0 0]);
end
duration=max(8,12*max(gains)/k+8*sqrt(md/k));
y=zeros(1,ceil(duration/dt));
for i=1:numel(y)
    age=pattern(1+mod(i-1,numel(pattern))); b=gains(age+1);
    sensed=double(i>1 || age==0);
    if mode=="impedance"
        u=(m/md)*(-k*x(1)-b*x(2))+(m/md-1)*sensed;
        acc=(1+u)/m;
        x=x+[dt*x(2)+dt^2*acc/2;dt*acc];
    else
        v=(md*v+dt*(sensed-k*z))/(md+dt*b+dt^2*k);
        z=z+dt*v;
        x=P(1:2,:)*[x;kp*z+1];
    end
    y(i)=x(1)/equilibrium;
end
assert(abs(y(end)-1)<.001,'Free step did not settle');
t90=dt*find(y>=.9,1); overshoot=100*max(0,max(y)-1);
end
