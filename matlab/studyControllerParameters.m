function studyControllerParameters(outdir)
% Fixed, brand-independent lumped plant. Gains are selected at two environment
% stiffnesses, then frozen before changing plant inertia, stiffness and servo rate.
if nargin==0, outdir=fullfile(fileparts(mfilename('fullpath')),'results'); end
if ~isfolder(outdir), mkdir(outdir); end
m=3; hz=12; len=8;
% Exact Jury boundaries of a force-driven free mass with a held PD effort.
% Exercise both sides independently with the same ZOH map used in contact.
for delta=[.004 .008 .012]
    md=2; k=200; thresholds=[k*delta/2 2*md/delta];
    for damping=[.9 1.1]*thresholds(1)
        assert((max(abs(eig(contactTransition("impedance",m,0,0,md,damping,k,delta,hz))))<1)...
            ==(damping>thresholds(1)));
    end
    for damping=[.9 1.1]*thresholds(2)
        assert((max(abs(eig(contactTransition("impedance",m,0,0,md,damping,k,delta,hz))))<1)...
            ==(damping<thresholds(2)));
    end
end
columns={'mode','plant_kg','virtual_kg','K_N_m','zeta_fresh','stale_ratio','dt_s',...
    'environment_N_m','servo_Hz','fresh_B','stale_B','rho_lower','rho_upper',...
    'classification','fresh_t90_s','stale_t90_s','fresh_overshoot_percent','rho_fresh','rho_stale'};
rows=cell(1458,numel(columns)); i=0;
for mode=["impedance","admittance"]
    for md=[1.5 3 4.5]
        for k=[100 200 400]
            for zeta=[.7 1 1.4]
                for ratio=[1 1.5 2]
                    gains=2*zeta*sqrt(k*md)*[1 ratio];
                    for dt=[.004 .008 .012]
                        [fresh,over]=freeForceStep(mode,m,gains,0,md,k,dt,hz);
                        stale=freeForceStep(mode,m,gains,1,md,k,dt,hz);
                        for ke=[1000 8000 24000]
                            [a,b]=maps(mode,m,md,k,gains,ke,dt,hz);
                            [lo,hi]=switchingBounds(a,b,len);
                            i=i+1;
                            rows(i,:)={mode,m,md,k,zeta,ratio,dt,ke,hz,gains(1),...
                                gains(2),lo,hi,label(lo,hi),fresh,stale,over,max(abs(eig(a))),max(abs(eig(b)))};
                        end
                    end
                end
            end
        end
    end
end
assert(i==size(rows,1));
grid=cell2table(rows,'VariableNames',columns);
writetable(grid,fullfile(outdir,'parameter_grid.csv'));

% Compare against the best fixed-damping candidate at the same static
% compliance, control period, overshoot ceiling and stability requirement.
choices=table(); holdout=table(); witnesses={};
for mode=["impedance","admittance"]
    pool=grid(grid.mode==mode & grid.K_N_m==200 & grid.dt_s==.008,:);
    low=pool(pool.environment_N_m==8000,:); high=pool(pool.environment_N_m==24000,:);
    assert(isequal(low(:,3:7),high(:,3:7)));
    low.design_upper=max(low.rho_upper,high.rho_upper);
    low=low(low.design_upper<1-1e-7 & low.fresh_overshoot_percent<=5,:);
    for policy=["fixed","scheduled"]
        if policy=="fixed", candidates=low(low.stale_ratio==1,:);
        else, candidates=low(low.stale_ratio>1,:); end
        if isempty(candidates), continue; end
        candidates=sortrows(candidates,{'fresh_t90_s','stale_t90_s','design_upper'});
        selected=candidates(1,:); selected.policy=policy;
        choices=[choices;selected]; %#ok<AGROW>
        freqs=12; if mode=="admittance", freqs=[10 14]; end
        for plantMass=[2.7 3.3]
            for ke=[16000 32000]
                for servo=freqs
                    gains=[selected.fresh_B selected.stale_B];
                    [a,b]=maps(mode,plantMass,selected.virtual_kg,200,gains,ke,.008,servo);
                    [lo,hi,w,p]=switchingBounds(a,b,12);
                    row=table(mode,policy,plantMass,ke,servo,lo,hi,label(lo,hi),...
                        'VariableNames',{'mode','policy','plant_kg','environment_N_m',...
                        'servo_Hz','rho_lower','rho_upper','classification'});
                    holdout=[holdout;row]; %#ok<AGROW>
                    item=struct('mode',mode,'policy',policy,'m',plantMass,'ke',ke,...
                        'hz',servo,'md',selected.virtual_kg,'k',200,'gains',gains,...
                        'dt',.008,'word',w,'metric',p,'lower',lo,'upper',hi);
                    witnesses{end+1}=item; %#ok<AGROW>
                end
            end
        end
    end
end
% Independent anchors keep both architectures represented even when a grid
% contains no design meeting the hard-contact constraints.
anchors={}; n=0;
for mode=["impedance","admittance"]
    for ke=[1000 8000 24000]
        gains=2*sqrt(3*200)*[1 1];
        [a,b]=maps(mode,m,3,200,gains,ke,.008,12);
        if mode=="impedance"
            assert(norm(a-b,'fro')<1e-12,'Mass-matched fixed impedance must cancel sensed-force feedback');
        end
        % Mass/force rescaling at identical dimensionless parameters.
        [a3,b3]=maps(mode,3*m,9,600,3*gains,3*ke,.008,12);
        assert(norm(a-a3,'fro')+norm(b-b3,'fro')<1e-10);
        for horizon=[1 4 8 12]
            [lo,hi,w,p]=switchingBounds(a,b,horizon);
            n=n+1;
            anchors(n,:)={mode,ke,horizon,lo,hi,label(lo,hi)}; %#ok<AGROW>
        end
        item=struct('mode',mode,'policy',"matched_anchor",'m',m,'ke',ke,...
            'hz',hz,'md',3,'k',200,'gains',gains,'dt',.008,...
            'word',w,'metric',p,'lower',lo,'upper',hi);
        witnesses{end+1}=item; %#ok<AGROW>
    end
end
% Replay the grid point whose two constant ages decay but a mixed period grows.
mode="admittance"; md=3; k=400; ke=24000; dt=.008;
gains=2*1.4*sqrt(k*md)*[1 1.5];
[a,b]=maps(mode,m,md,k,gains,ke,dt,hz);
[lo,hi,w,p]=switchingBounds(a,b,8);
assert(max(abs(eig(a)))<1 && max(abs(eig(b)))<1 && lo>1+1e-7);
witnesses{end+1}=struct('mode',mode,'policy',"mixed_age_example",'m',m,'ke',ke,...
    'hz',hz,'md',md,'k',k,'gains',gains,'dt',dt,'word',w,'metric',p,'lower',lo,'upper',hi);
% Follow-up after the primary grid: vary only servo frequency and fixed damping.
servoRows={}; count=0; md=3; k=200; dt=.008;
for servo=[8 12 24 48]
    for zeta=[1.4 2 3 4 5 6]
        gains=2*zeta*sqrt(k*md)*[1 1];
        [t90,overshoot]=freeForceStep("admittance",m,gains,0,md,k,dt,servo);
        for ke=[8000 24000]
            [a,b]=maps("admittance",m,md,k,gains,ke,dt,servo);
            [lo,hi]=switchingBounds(a,b,8);
            count=count+1;
            servoRows(count,:)={servo,zeta,gains(1),ke,t90,overshoot,lo,hi,label(lo,hi)}; %#ok<AGROW>
        end
    end
end
servoGrid=cell2table(servoRows,'VariableNames',{'servo_Hz','zeta','B_Ns_m','environment_N_m',...
    'fresh_t90_s','overshoot_percent','rho_lower','rho_upper','classification'});
writetable(servoGrid,fullfile(outdir,'parameter_servo.csv'));
% Replay the fastest feasible design at the original and reduced servo frequencies.
for servo=[8 12]
    soft=servoGrid(servoGrid.servo_Hz==servo & servoGrid.environment_N_m==8000,:);
    hard=servoGrid(servoGrid.servo_Hz==servo & servoGrid.environment_N_m==24000,:);
    assert(isequal(soft.zeta,hard.zeta));
    feasible=soft.rho_upper<1-1e-7 & hard.rho_upper<1-1e-7 & soft.overshoot_percent<=5;
    ranked=sortrows(soft(feasible,:),{'fresh_t90_s','zeta'});
    if isempty(ranked), continue; end
    gains=ranked.B_Ns_m(1)*[1 1];
    for ke=[8000 24000]
        [a,b]=maps("admittance",m,md,k,gains,ke,dt,servo);
        [lo,hi,w,p]=switchingBounds(a,b,8);
        witnesses{end+1}=struct('mode',"admittance",'policy',"servo_damping",'m',m,'ke',ke,...
            'hz',servo,'md',md,'k',k,'gains',gains,'dt',dt,'word',w,'metric',p,'lower',lo,'upper',hi); %#ok<AGROW>
    end
end
writetable(cell2table(anchors,'VariableNames',{'mode','environment_N_m','word_length',...
    'rho_lower','rho_upper','classification'}),fullfile(outdir,'parameter_anchors.csv'));
writetable(choices,fullfile(outdir,'parameter_selection.csv'));
writetable(holdout,fullfile(outdir,'parameter_holdout.csv'));
fid=fopen(fullfile(outdir,'parameter_witnesses.json'),'w');
assert(fid>=0); cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode([witnesses{:}]));
disp(groupsummary(grid,{'mode','classification'}));
disp(choices(:,{'mode','policy','virtual_kg','zeta_fresh','stale_ratio','design_upper','fresh_t90_s','stale_t90_s'}));
end

function name=label(lo,hi)
if hi<1-1e-7, name="certified";
elseif lo>1+1e-7, name="growth_witness";
else, name="inconclusive"; end
end

function [a,b]=maps(mode,m,md,k,gains,ke,dt,hz)
tau=sqrt(md/k);
scale=[1 tau];
if mode=="admittance", scale=[scale scale]; end
scale=diag([scale 1/ke]);
a=scale*contactTransition(mode,m,ke,0,md,gains(1),k,dt,hz,1)/scale;
b=scale*contactTransition(mode,m,ke,1,md,gains(2),k,dt,hz,1)/scale;
end
