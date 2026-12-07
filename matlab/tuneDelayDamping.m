function summary = tuneDelayDamping(outdir,masses)
% Finite periodic-pattern design and a longer-period holdout.
% Each pattern uses 50% fresh samples and 50% one-sample-old force readings.
train = balancedPatterns(8);
holdout = balancedPatterns(16);
names = ["project_start","raised"]; modes=["impedance","admittance"];
stiffness = [40000 21750]; rows=cell(4,11); row=0;
for i=1:2
    for b=40:2:100
        [A0,A1]=maps(modes(i),masses(i),stiffness(i),b);
        worst=worstRadius(train,A0,A1);
        if worst<=0.995, break; end
    end
    assert(worst<=0.995,'No candidate satisfied the design margin');
    chosen=b;
    for b=[40,chosen]
        [A0,A1]=maps(modes(i),masses(i),stiffness(i),b);
        [rho16,word]=worstRadius(holdout,A0,A1);
        row=row+1;
        rows(row,:)={names(i),modes(i),stiffness(i),b,worstRadius(train,A0,A1),...
            rho16,string(char('0'+word)),max(abs(eig(A0))),max(abs(eig(A1))),...
            size(train,1),size(holdout,1)};
    end
end
summary=cell2table(rows,'VariableNames',{'pose','mode','contact_N_m','damping_Ns_m',...
    'worst_rho_8','worst_rho_16','worst_pattern_16','all_fresh_rho','all_stale_rho','train_patterns','holdout_patterns'});
writetable(summary,fullfile(outdir,'damping_design.csv'));
disp(summary(:,[1,2,4,5,6,8,9]));
end

function words=balancedPatterns(n)
indices=nchoosek(1:n,n/2);
words=false(size(indices,1),n);
for i=1:size(words,1), words(i,indices(i,:))=true; end
end

function [A0,A1]=maps(mode,m,ke,b)
A0=contactTransition(mode,m,ke,0,2,b,200,.008,12,1);
A1=contactTransition(mode,m,ke,1,2,b,200,.008,12,1);
end

function [rho,word]=worstRadius(words,A0,A1)
n=size(words,2); rho=0; word=words(1,:);
for i=1:size(words,1)
    P=eye(size(A0));
    for j=1:n
        if words(i,j), P=A1*P; else, P=A0*P; end
    end
    r=max(abs(eig(P)))^(1/n);
    if r>rho, rho=r; word=words(i,:); end
end
end
