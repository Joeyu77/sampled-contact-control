function [a,b,plant,commands] = endpointMaps(md,B,K,h,m,ke,s,d,lead)
% Scaled states [x, h*xdot, z, h*zdot, previous x]. The force at
% maintained contact is -ke*x. s=kp*h^2/m, d=kd*h/m.
if nargin<9, lead=0; end
plant=[0 1 0; -s-ke*h^2/m -d s; 0 0 0];
p=expm(plant);
den=md+h*B+h^2*K;
commands=zeros(3,5,2); maps=zeros(5,5,2);
for age=0:1
    % Implicit spring uses x + (z_next-z), tying DC stiffness to the endpoint.
    velocity=[-h^2*K 0 0 md 0]/den;
    forceIndex=1+4*age;
    velocity(forceIndex)=velocity(forceIndex)-ke*h^2/den;
    command=velocity+[0 0 1 0 0];
    t=[eye(2,5);command+(lead/h)*velocity];
    commands(:,:,age+1)=t;
    maps(:,:,age+1)=[p(1:2,:)*t; command; velocity; 1 0 0 0 0];
end
a=maps(:,:,1); b=maps(:,:,2);
end
