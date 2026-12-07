function [lower,upper,word,metric] = switchingBounds(a,b,len)
% Bounds on the joint spectral radius of two dimensionless transition maps.
% Every length-len word is tested. A single positive metric is used for all
% words when evaluating an upper bound. No distribution of sample age is assumed.
n=size(a,1); identity=eye(n); products=identity;
for j=1:len
    products=cat(3,pagemtimes(a,products),pagemtimes(b,products));
end
radii=zeros(size(products,3),1);
for i=1:numel(radii)
    radii(i)=max(abs(eig(products(:,:,i))));
end
[r,index]=max(radii); lower=r^(1/len);
word=fliplr(dec2bin(index-1,len));
metric=identity; upper=max(pagesvd(products),[],'all')^(1/len);
ka=kron(a',a'); kb=kron(b',b');
for mix=[0 .25 .5 .75 1]
    % These five Lyapunov solves propose metrics only. The worst-word
    % singular-value test below determines whether a proposal certifies decay.
    system=eye(n*n)-mix*ka-(1-mix)*kb;
    if rcond(system)<1e-12, continue; end
    p=reshape(system\identity(:),n,n); p=(p+p')/2;
    [rchol,flag]=chol(p);
    if flag~=0 || rcond(rchol)<1e-6, continue; end
    transformed=pagemtimes(rchol,pagemrdivide(products,rchol));
    candidate=max(pagesvd(transformed),[],'all')^(1/len);
    if candidate<upper
        upper=candidate; metric=p;
    end
end
assert(isfinite(upper) && lower<=upper+1e-8,'Inconsistent spectral bounds');
end
