function summary = studyAgeDamping(outdir)
% Choose fresh/stale damping at two specified UR16e contact operating points.
root=fileparts(mfilename('fullpath'));
if nargin==0, outdir=fullfile(root,'results'); end
if ~isfolder(outdir), mkdir(outdir); end
poses=["project_start","raised"]; modes=["impedance","admittance"];
q=deg2rad([-117.88 -102.83 -81.13 -176.84 -92.72 147.87;0 -75 30 -30 45 45]);
stiffness=[40000 21750]; grid=40:2:100; limit=.995;
rows={}; sensitivity={}; transfer={};
for i=1:2
    m=urAxisModel(fullfile(root,'model','ur16e.urdf'),q(i,:),[0;0;1]);
    mode=modes(i); ke=stiffness(i);
    [fixed,scheduled]=tune(mode,m,ke,12,grid,limit);
    designHz=12;
    if mode=="admittance", designHz=[10 12 14]; end
    [robustFixed,robustScheduled]=tune(mode,m,ke*[.9 1 1.1],designHz,grid,limit);
    pairs=[40 40;44 44;fixed;scheduled;robustFixed;robustScheduled];
    policies=["fixed40","fixed44","tuned_fixed","age_scheduled","robust_fixed","robust_scheduled"];
    for j=1:size(pairs,1)
        gains=pairs(j,:);
        a=transition(mode,m,ke,0,gains(1),12); b=transition(mode,m,ke,1,gains(2),12);
        [rho,word]=worstWord(a,b,12);
        [tFresh,overFresh]=freeStep(mode,m,gains,0);
        tAlternating=freeStep(mode,m,gains,[0 1]);
        tStale=freeStep(mode,m,gains,1);
        rows(end+1,:)={poses(i),mode,ke,policies(j),gains(1),gains(2),rho,...
            string(word),tFresh,tAlternating,tStale,overFresh}; %#ok<AGROW>
        if ismember(policies(j),["fixed40","robust_fixed","robust_scheduled"])
            for robot=["ur5e","ur10e","ur16e"]
                modelFile=fullfile(root,'model',robot+".urdf");
                armMass=urAxisModel(modelFile,q(i,:),[0;0;1]);
                fresh=transition(mode,armMass,ke,0,gains(1),12);
                stale=transition(mode,armMass,ke,1,gains(2),12);
                [r,w]=worstWord(fresh,stale,12);
                transfer(end+1,:)={robot,poses(i),mode,armMass,ke,policies(j),...
                    gains(1),gains(2),r,string(w)}; %#ok<AGROW>
            end
        end
        for scale=[0.9 0.95 1 1.05 1.1]
            frequencies=12;
            if mode=="admittance", frequencies=10:14; end
            for hz=frequencies
                a=transition(mode,m,ke*scale,0,gains(1),hz);
                b=transition(mode,m,ke*scale,1,gains(2),hz);
                usedInRobustGrid=ismember(scale,[.9 1 1.1]) && ismember(hz,designHz);
                [heldRho,heldWord]=worstWord(a,b,12);
                sensitivity(end+1,:)={poses(i),mode,policies(j),ke*scale,hz,...
                    usedInRobustGrid,heldRho,string(heldWord)}; %#ok<AGROW>
            end
        end
    end
end
summary=cell2table(rows,'VariableNames',{'pose','mode','contact_N_m','policy','fresh_B',...
    'stale_B','worst_rho_12','worst_word_12','fresh_t90_s','alternating_t90_s',...
    'stale_t90_s','fresh_overshoot_percent'});
writetable(summary,fullfile(outdir,'age_damping.csv'));
writetable(cell2table(sensitivity,'VariableNames',{'pose','mode','policy','contact_N_m',...
    'servo_Hz','in_robust_design_grid','worst_rho_12','worst_word_12'}),fullfile(outdir,'age_sensitivity.csv'));
disp(summary(:,[2 4:7 9:11]));
writetable(cell2table(transfer,'VariableNames',{'robot','pose','mode','mass_kg','contact_N_m',...
    'policy','fresh_B','stale_B','worst_rho_12','worst_word_12'}),fullfile(outdir,'arm_transfer.csv'));
end

function [fixed,scheduled]=tune(mode,m,stiffness,frequencies,grid,limit)
conditions=numel(stiffness)*numel(frequencies);
maps=cell(2,numel(grid),conditions); bounds=zeros(2,numel(grid));
index=0;
for ke=stiffness
    for hz=frequencies
        index=index+1;
        for j=1:numel(grid)
            for age=0:1
                a=transition(mode,m,ke,age,grid(j),hz);
                maps{age+1,j,index}=a;
                bounds(age+1,j)=max(bounds(age+1,j),max(abs(eig(a))));
            end
        end
    end
end
fixed=[]; scheduled=[];
% Lowest fresh gain first, then lowest stale gain. Uniform policies are
% assessed on exactly the same operating points and periodic words.
for fresh=find(bounds(1,:)<=limit)
    for stale=find(bounds(2,:)<=limit)
        if stale<fresh || (~isempty(scheduled) && stale~=fresh), continue; end
        feasible=true;
        for c=1:conditions
            if worstWord(maps{1,fresh,c},maps{2,stale,c},8)>limit
                feasible=false; break
            end
        end
        if ~feasible, continue; end
        if isempty(scheduled), scheduled=grid([fresh stale]); end
        if fresh==stale, fixed=grid([fresh stale]); return; end
    end
end
error('No feasible fixed comparison in the gain grid');
end

function a=transition(mode,m,ke,age,b,hz)
a=contactTransition(mode,m,ke,age,2,b,200,.008,hz,1);
end

function [worst,word]=worstWord(a,b,n)
% Recursively build each prefix once. Enumerate every binary periodic word.
products=eye(size(a));
for j=1:n
    products=cat(3,pagemtimes(a,products),pagemtimes(b,products));
end
worst=0; index=1;
for j=1:size(products,3)
    r=max(abs(eig(products(:,:,j))))^(1/n);
    if r>worst, worst=r; index=j; end
end
word=fliplr(dec2bin(index-1,n));
end

function [t90,overshoot]=freeStep(mode,m,gains,pattern)
% Unit external force step from rest, including its direct action on the plant.
dt=.008; md=2; k=200; wn=2*pi*12; x=[0;0]; z=0; v=0;
equilibrium=1/k;
if mode=="admittance"
    kp=m*wn^2; equilibrium=equilibrium+1/kp;
    P=expm(dt*[0 1 0;-wn^2 -2*wn 1/m;0 0 0]);
end
y=zeros(1,500);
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
