function studyEndpointAdmittance(outdir)
if nargin==0, outdir=fullfile(fileparts(mfilename('fullpath')),'results'); end
if ~isfolder(outdir), mkdir(outdir); end
h=.008; m=3; K=200; base=2*pi*12*h; rows=[];
% The kp/kd rectangle strictly contains the requested frequency/damping box.
s=(base*[.9 1.1]).^2; d=2*base*[.9*.8 1.1*1.2];
points=[s(1) d(1);s(1) d(2);s(2) d(1);s(2) d(2);base^2 2*base];
for md=[1.5 3 6 9 12 15 18 24 36 48]
    for B=[30 45 55 65 70 75 80 90 100 120 150 180 210 225 245 280 320]
        for lead=[0 .008 .016 .024 .032 .040]
            growth=0;
            for u=1:size(points,1)
                for ke=[0 8000 24000]
                    [a,b]=endpointMaps(md,B,K,h,m,ke,points(u,1),points(u,2),lead);
                    growth=max([growth;abs(eig(a));abs(eig(b));sqrt(abs(eig(a*b)))]);
                end
            end
            t90=NaN; over=NaN;
            if growth<.9995
                t90=0; over=0;
                for u=1:size(points,1)
                    [t,o]=endpointStep(md,B,K,h,m,points(u,1),points(u,2),lead);
                    t90=max(t90,t); over=max(over,o);
                end
            end
            rows(end+1,:)=[md B lead growth t90 over]; %#ok<AGROW>
        end
    end
end
grid=array2table(rows,'VariableNames',{'Md','B','lead_s','screen_growth','screen_t90_s','overshoot_pct'});
writetable(grid,fullfile(outdir,'endpoint_grid.csv'));
pool=sortrows(grid(grid.overshoot_pct<=5 & grid.screen_growth<.9995,:),{'screen_t90_s','screen_growth','Md','B','lead_s'});
disp(pool(1:min(12,height(pool)),:));
% Benchmark the previous 12 Hz / damping-ratio-five setting under the same DC law.
baseRow=grid(grid.Md==3 & grid.B==245 & grid.lead_s==0,:);
certs={}; details=[]; checked={}; selected=table();
for policy=["baseline","no_lead","with_lead"]
    if policy=="baseline", group=baseRow;
    elseif policy=="no_lead", group=pool(pool.lead_s==0,:);
    else, group=pool(pool.lead_s>0,:); end
    for j=1:height(group)
        r=group(j,:); items={}; upper=0;
        for ke=[0 8000 24000]
            maps=[];
            for u=1:size(points,1)
                [a,b]=endpointMaps(r.Md,r.B,K,h,m,ke,points(u,1),points(u,2),r.lead_s);
                maps=cat(3,maps,a,b);
            end
            R=endpointMetric(maps);
            if isempty(R), upper=inf; break; end
            [bound,n]=endpointCover(r.Md,r.B,r.lead_s,ke,R);
            upper=max(upper,bound);
            if ~isfinite(upper), break; end
            items{end+1}=struct('policy',policy,'Md',r.Md,'B',r.B,'lead',r.lead_s,...
                'ke',ke,'R',R,'upper',bound,'leaves',n); %#ok<AGROW>
        end
        checked(end+1,:)={policy,r.Md,r.B,r.lead_s,isfinite(upper)}; %#ok<AGROW>
        if ~isfinite(upper), continue; end
        certs=[certs items]; %#ok<AGROW>
        % Physical frequency/damping pairs, with both damping and natural frequency varied independently.
        for hz=linspace(10.8,13.2,9)
            for damping=linspace(.8,1.2,9)
                [t,o,c,ageTimes]=endpointStep(r.Md,r.B,K,h,m,(2*pi*hz*h)^2,2*damping*2*pi*hz*h,r.lead_s);
                details(end+1,:)=[numel(certs)/3 hz damping t o c ageTimes]; %#ok<AGROW>
            end
        end
        % Separately enclose the forced response over the continuous error box.
        % Start at the screen time and allow up to 10 additional samples.
        tick=round(r.screen_t90_s/h);
        for deadline=tick:tick+10
            [floorX,cells]=endpointTimeBound(r.Md,r.B,r.lead_s,deadline);
            if floorX>.9, break; end
        end
        assert(floorX>.9,'Unable to bound response time over the error box');
        r.policy=policy; r.bound=upper; r.case_id=numel(certs)/3;
        r.certified_t90_s=h*deadline; r.displacement_floor=floorX; r.time_cells=cells;
        selected=[selected;r]; %#ok<AGROW>
        fprintf('%s: Md %g B %g lead %g, bound %.9f\n',policy,r.Md,r.B,r.lead_s,upper);
        break;
    end
end
assert(~isempty(selected),'No design certified in the search');
disp(selected);
writetable(selected,fullfile(outdir,'endpoint_designs.csv'));
writetable(cell2table(checked,'VariableNames',{'policy','Md','B','lead_s','certified'}),fullfile(outdir,'endpoint_attempts.csv'));
writetable(array2table(details,'VariableNames',{'case_id','servo_Hz','damping','t90_s','overshoot_pct','compliance_m_N','fresh_t90_s','stale_t90_s'}),fullfile(outdir,'endpoint_steps.csv'));
winner=selected(selected.policy=="with_lead",:);
ablation=[];
for lead=[0 winner.lead_s]
    [a,b]=endpointMaps(winner.Md,winner.B,K,h,m,24000,base^2,2*base,lead);
    ablation(end+1,:)=[winner.Md winner.B lead max(abs(eig(a))) max(abs(eig(b)))]; %#ok<AGROW>
end
writetable(array2table(ablation,'VariableNames',{'Md','B','lead','rho_fresh','rho_stale'}),...
    fullfile(outdir,'endpoint_ablation.csv'));
fid=fopen(fullfile(outdir,'endpoint_certificates.json'),'w'); assert(fid>=0);
cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode([certs{:}]));
end
