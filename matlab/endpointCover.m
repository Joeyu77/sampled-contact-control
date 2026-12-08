function [upper,leaves]=endpointCover(md,B,lead,ke,R)
% Enclose exp(G) by its bilinear interpolant on each parameter cell.
m=3; h=.008; K=200; nominal=2*pi*12*h;
s=(nominal*[.9 1.1]).^2; d=2*nominal*[.9*.8 1.1*1.2];
[~,~,g,t]=endpointMaps(md,B,K,h,m,ke,s(2),d(2),lead);
secondS=derivativeBound(abs(g),[0 0 0;1 0 1;0 0 0]);
secondD=derivativeBound(abs(g),[0 0 0;0 1 0;0 0 0]);
stack=[s d 0]; leaves=0; upper=0;
while ~isempty(stack)
    box=stack(end,:); stack(end,:)=[];
    % Linear interpolation error <= width^2/8 times the second derivative.
    err=(diff(box(1:2))^2*secondS+diff(box(3:4))^2*secondD)/8+1e-13;
    vertex=0; extra=0;
    for j=1:2
        radius=abs(R(:,1:2))*err(1:2,:)*abs(t(:,:,j)/R);
        extra=max(extra,norm(radius,'fro'));
    end
    for ss=box(1:2)
        for dd=box(3:4)
            [a,b]=endpointMaps(md,B,K,h,m,ke,ss,dd,lead);
            vertex=max([vertex,norm(R*a/R),norm(R*b/R)]);
        end
    end
    bound=vertex+extra;
    if bound<1-1e-8
        leaves=leaves+1; upper=max(upper,bound); continue;
    end
    if box(5)>=16 || vertex>=1-1e-8, upper=inf; return; end
    if mod(box(5),2)==0, k=1; else, k=3; end
    low=box; high=box; split=mean(box(k:k+1));
    low(k+1)=split; high(k)=split; low(5)=box(5)+1; high(5)=low(5);
    stack=[stack;low;high]; %#ok<AGROW>
end
end

function result=derivativeBound(g,e)
% Entrywise majorant of the second Frechet derivative from the exponential series.
z=zeros(3);
block=expm([g e z;z g e;z z g]);
result=2*block(1:3,7:9);
end
