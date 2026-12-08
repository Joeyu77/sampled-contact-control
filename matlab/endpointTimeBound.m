function [lower,leaves]=endpointTimeBound(md,B,lead,N)
% Lower-bound normalized displacement at tick N over the entire kp/kd box.
% Degree-one Taylor models retain shared parameter dependence during powering.
h=.008; K=200; m=3; base=2*pi*12*h;
stack=[(base*[.9 1.1]).^2 2*base*[.9*.8 1.1*1.2] 0];
leaves=0; lower=inf;
while ~isempty(stack)
    box=stack(end,:); stack(end,:)=[];
    s=mean(box(1:2)); d=mean(box(3:4));
    rs=diff(box(1:2))/2; rd=diff(box(3:4))/2;
    g=[0 1 0 0;-s -d s 1;zeros(2,4)];
    gs=zeros(4); gs(2,:)=[-rs 0 rs 0]; gd=zeros(4); gd(2,2)=-rd;
    z=zeros(4); p=expm(g);
    u=expm([g gs;z g]); v=expm([g gd;z g]);
    % Half the second directional derivative majorized uniformly along the segment.
    e=abs(gs)+abs(gd); major=abs(g)+e;
    tail=expm([major e z;z major e;z z major]);
    physical={p(1:2,:),u(1:2,5:8),v(1:2,5:8),tail(1:2,9:12)+1e-13};
    den=md+h*B+h^2*K;
    vel=[-h^2*K 0 0 md h^2*K]/den;
    pos=[0 0 1 0 0]+vel;
    input=[eye(2,5);pos+(lead/h)*vel;0 0 0 0 h^2*K/m];
    dynamics=cell(1,4); onset=cell(1,4);
    for j=1:4
        if j==4, top=physical{j}*abs(input); else, top=physical{j}*input; end
        if j==1, rest=[pos;vel;0 0 0 0 1]; else, rest=zeros(3,5); end
        dynamics{j}=[top;rest];
        % Initially stale measurement is zero. The 1 N load acts immediately.
        stale=physical{j}(:,4)*h^2*K/m;
        onset{j}=[dynamics{j}(:,5),[stale;0;0;double(j==1)]];
    end
    exponent=N-1;
    while exponent>0
        if mod(exponent,2), onset=product(dynamics,onset); end
        exponent=floor(exponent/2);
        if exponent>0, dynamics=product(dynamics,dynamics); end
    end
    value=min(onset{1}(1,:)-abs(onset{2}(1,:))-abs(onset{3}(1,:))-onset{4}(1,:));
    if isfinite(value) && value>.9+1e-8
        leaves=leaves+1; lower=min(lower,value); continue;
    end
    if min(onset{1}(1,:))<=.9 || box(5)>=20
        lower=-inf; return;
    end
    if mod(box(5),2)==0, k=1; else, k=3; end
    left=box; right=box; split=mean(box(k:k+1));
    left(k+1)=split; right(k)=split; left(5)=box(5)+1; right(5)=left(5);
    stack=[stack;left;right]; %#ok<AGROW>
end
end

function c=product(a,b)
% x=x0+u*x1+v*x2+err, |u|,|v|<=1, |err|<=x3 entrywise.
c={a{1}*b{1}, a{2}*b{1}+a{1}*b{2}, a{3}*b{1}+a{1}*b{3},...
    abs(a{1})*b{4}+a{4}*abs(b{1})+...
    (abs(a{2})+abs(a{3})+a{4})*(abs(b{2})+abs(b{3})+b{4})};
end
