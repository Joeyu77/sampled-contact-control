function R=endpointMetric(maps)
% Find a common quadratic norm by separating hyperplanes on trace(P)=1.
% Each returned Cholesky factor is checked directly by the caller.
n=size(maps,1); ident=eye(n); a=mean(maps,3);
p=reshape((eye(n*n)-kron(a',a'))\ident(:),n,n);
[base,flag]=chol((p+p')/2);
if flag, R=[]; return; end
maps=pagemrdivide(pagemtimes(base,maps),base);
% Orthonormal basis for symmetric trace-free perturbations.
basis=zeros(n,n,n*(n+1)/2-1); idx=0;
for i=1:n-1
    idx=idx+1; basis(1:i,1:i,idx)=eye(i)/sqrt(i*(i+1));
    basis(i+1,i+1,idx)=-i/sqrt(i*(i+1));
    for j=i+1:n
        idx=idx+1; basis(i,j,idx)=1/sqrt(2); basis(j,i,idx)=1/sqrt(2);
    end
end
basis=reshape(basis,n*n,[]); dim=size(basis,2);
center=zeros(dim,1); shape=eye(dim); R=[];
for iter=1:1800
    p=ident/n+reshape(basis*center,n,n);
    % Include P itself so that the metric is positive definite.
    constraints=cat(3,p,p-pagemtimes(pagetranspose(maps),pagemtimes(p,maps))/.9995^2);
    worst=inf;
    for k=1:size(constraints,3)
        q=constraints(:,:,k); [v,ev]=eig((q+q')/2,'vector');
        [value,j]=min(ev);
        if value<worst, worst=value; vec=v(:,j); which=k; end
    end
    if worst>1e-9, R=chol(p)*base; return; end
    g=vec*vec';
    if which>1
        av=maps(:,:,which-1)*vec; g=g-av*av'/.9995^2;
    end
    normal=basis'*g(:); v=shape*normal; denom=normal'*v;
    if denom<=eps^2, return; end
    unit=v/sqrt(denom);
    center=center+unit/(dim+1);
    shape=(dim^2/(dim^2-1))*(shape-2/(dim+1)*(unit*unit'));
end
end
