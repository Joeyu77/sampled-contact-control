function [t90,overshoot,compliance,ageTimes] = endpointStep(md,B,K,h,m,s,d,lead)
% Either age selects the same constant force after the first sample.
[a,~,plant]=endpointMaps(md,B,K,h,m,0,s,d,lead);
p=expm(plant); drive=h^2/(md+h*B+h^2*K);
direct=[p(1:2,3)*h^2/(m*s);0;0;0];
sensed=[p(1:2,3)*(1+lead/h)*drive;drive;drive;0];
steady=(eye(5)-a)\(direct+sensed); compliance=steady(1);
assert(abs(K*compliance-1)<1e-9);
[v,lambda]=eig(a,'vector'); assert(rcond(v)>1e-10 && max(abs(lambda))<1);
weights=v(1,:).'.*(v\([direct+sensed direct]-steady));
% Bound the remaining tail for both histories to 1e-8 of the final response.
mass=max(sum(abs(weights),1))*K;
samples=max(2,ceil(log(1e-8/max(1,mass))/log(max(abs(lambda))))+1);
powers=bsxfun(@power,reshape(lambda,1,[]),reshape(0:samples-1,[],1));
y=K*(compliance+real(powers*weights));
first=[find(y(:,1)>=.9,1) find(y(:,2)>=.9,1)];
assert(numel(first)==2 && all(abs(y(end,:)-1)<1e-7));
ageTimes=h*first; t90=max(ageTimes); overshoot=100*max(0,max(y,[],'all')-1);
end
